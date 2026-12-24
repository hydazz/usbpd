//! Drive the public source loop with wire packets and a manually advanced clock.
use core::cell::{Cell, RefCell};
use core::future::poll_fn;
use core::pin::pin;
use core::task::Poll;
use std::collections::VecDeque;

use embassy_futures::poll_once;
use usbpd_traits::{Driver, DriverRxError, DriverTxError};

use super::*;
use crate::source::device_policy_manager::{DevicePolicyManager, DrpDevicePolicyManager};

thread_local! {
    static NOW: Cell<u64> = const { Cell::new(0) };
}

struct Clock;

impl Timer for Clock {
    async fn after_millis(ms: u64) {
        let end = NOW.get() + ms;
        poll_fn(|_| {
            if NOW.get() >= end {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await
    }
}

fn offers(rails: &[(u16, u16)]) -> SourceCapabilities {
    let pdos = rails
        .iter()
        .map(|&(volts, ma)| {
            PowerDataObject::FixedSupply(
                FixedSupply(0)
                    .with_raw_voltage(volts * 20)
                    .with_raw_max_current(ma / 10),
            )
        })
        .collect();
    SourceCapabilities::new_with_pdos(pdos)
}

// SOP, PD 2.0, UFP, Request for PDO 4 at 1 A.
const REQUEST: [u8; 6] = [0x42, 0x10, 0x64, 0x90, 0x01, 0x40];
const CAPS: MessageType = MessageType::Data(DataMessageType::SourceCapabilities);
const ACCEPT: MessageType = MessageType::Control(ControlMessageType::Accept);
const REJECT: MessageType = MessageType::Control(ControlMessageType::Reject);
const PS_RDY: MessageType = MessageType::Control(ControlMessageType::PsRdy);
const SOFT_RESET: MessageType = MessageType::Control(ControlMessageType::SoftReset);

struct Port {
    rx: Cell<Option<[u8; 6]>>,
    tx: RefCell<Vec<Header>>,
    results: RefCell<VecDeque<Result<(), DriverTxError>>>,
    unresponsive: Cell<bool>,
    hold_tx: Cell<bool>,
    reset: Cell<bool>,
    resets_sent: RefCell<Vec<u64>>,
    power_resets: RefCell<Vec<u64>>,
    event: Cell<Event>,
    caps: RefCell<SourceCapabilities>,
    evaluation: Cell<Option<CapabilityResponse>>,
    transitions: Cell<usize>,
    hold_transition: Cell<bool>,
}

impl Port {
    fn new() -> Self {
        NOW.set(0);
        Self {
            rx: Cell::new(Some(REQUEST)),
            tx: RefCell::default(),
            results: RefCell::default(),
            unresponsive: Cell::new(false),
            hold_tx: Cell::new(false),
            reset: Cell::new(false),
            resets_sent: RefCell::default(),
            power_resets: RefCell::default(),
            event: Cell::new(Event::None),
            caps: RefCell::new(offers(&[(5, 3000), (9, 3000), (15, 3000), (20, 2000)])),
            evaluation: Cell::new(Some(CapabilityResponse::Accept)),
            transitions: Cell::new(0),
            hold_transition: Cell::new(false),
        }
    }

    fn source(&self) -> Source<&Self, Clock, &Self> {
        Source::new(self, self, false).with_revision(SpecificationRevision::R2_0)
    }

    fn messages(&self) -> Vec<MessageType> {
        self.tx.borrow().iter().map(Header::message_type).collect()
    }
}

impl Driver for &Port {
    const HAS_AUTO_GOOD_CRC: bool = true;
    const HAS_AUTO_RETRY: bool = true;

    async fn wait_for_vbus(&mut self) {}

    async fn wait_for_hard_reset(&mut self) {
        poll_fn(|_| {
            if self.reset.take() {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await
    }

    async fn receive(&mut self, buf: &mut [u8]) -> Result<usize, DriverRxError> {
        poll_fn(|_| {
            if self.reset.take() {
                return Poll::Ready(Err(DriverRxError::HardReset));
            }
            let Some(frame) = self.rx.take() else {
                return Poll::Pending;
            };
            let length = 2 + 4 * usize::from(frame[1] >> 4);
            buf[..length].copy_from_slice(&frame[..length]);
            Poll::Ready(Ok(length))
        })
        .await
    }

    async fn transmit(&mut self, data: &[u8]) -> Result<(), DriverTxError> {
        self.tx.borrow_mut().push(Header::from_bytes(&data[..2]).unwrap());
        poll_fn(|_| {
            if self.hold_tx.get() {
                Poll::Pending
            } else {
                Poll::Ready(())
            }
        })
        .await;
        if let Some(result) = self.results.borrow_mut().pop_front() {
            return result;
        }
        if self.unresponsive.get() {
            Err(DriverTxError::Discarded)
        } else {
            Ok(())
        }
    }

    async fn transmit_hard_reset(&mut self) -> Result<(), DriverTxError> {
        if self.reset.take() {
            return Err(DriverTxError::HardReset);
        }
        self.resets_sent.borrow_mut().push(NOW.get());
        Ok(())
    }
}

impl DevicePolicyManager for &Port {
    const CONTINUE_DISCOVERY: bool = true;

    fn source_capabilities(&mut self) -> SourceCapabilities {
        self.caps.borrow().clone()
    }

    async fn evaluate_request(&mut self, _: &PowerSource) -> CapabilityResponse {
        poll_fn(|_| self.evaluation.get().map_or(Poll::Pending, Poll::Ready)).await
    }

    async fn transition_power(&mut self, _: &PowerSource) -> Result<(), ()> {
        self.transitions.set(self.transitions.get() + 1);
        poll_fn(|_| {
            if self.hold_transition.get() {
                Poll::Pending
            } else {
                Poll::Ready(Ok(()))
            }
        })
        .await
    }

    async fn hard_reset(&mut self) -> Result<(), ()> {
        self.power_resets.borrow_mut().push(NOW.get());
        Ok(())
    }

    async fn get_event(&mut self) -> Event {
        poll_fn(|_| match self.event.replace(Event::None) {
            Event::None => Poll::Pending,
            event => Poll::Ready(event),
        })
        .await
    }
}

#[cfg(feature = "epr")]
impl crate::source::device_policy_manager::EprDevicePolicyManager for &Port {}
impl DrpDevicePolicyManager for &Port {}
impl SourceDpm for &Port {}

#[test]
fn reset_during_send_never_echoes_or_finishes_the_exchange() {
    for (index, expected) in [
        (0, vec![CAPS]),
        (1, vec![CAPS, ACCEPT]),
        (2, vec![CAPS, ACCEPT, PS_RDY]),
    ] {
        let port = Port::new();
        port.results.borrow_mut().extend(core::iter::repeat_n(Ok(()), index));
        port.results.borrow_mut().push_back(Err(DriverTxError::HardReset));
        let mut source = port.source();
        let mut run = pin!(source.run());
        assert!(poll_once(run.as_mut()).is_pending());
        assert_eq!(port.messages(), expected);
        assert_eq!(port.transitions.get(), usize::from(index == 2));
        NOW.set(29);
        assert!(poll_once(run.as_mut()).is_pending());
        assert!(port.power_resets.borrow().is_empty());
        NOW.set(30);
        assert!(poll_once(run.as_mut()).is_pending());
        assert_eq!(*port.power_resets.borrow(), [30]);
        assert!(port.resets_sent.borrow().is_empty());
        assert_eq!(port.tx.borrow()[expected.len()].message_id(), 0);
    }
}

#[test]
fn reset_wins_over_simultaneous_policy_completion_and_response_deadlines() {
    enum Wait {
        Request,
        Evaluation,
        Transition,
        Reject,
        Discovery,
        SinkCap,
        Identity,
    }
    for wait in [
        Wait::Request,
        Wait::Evaluation,
        Wait::Transition,
        Wait::Reject,
        Wait::Discovery,
        Wait::SinkCap,
        Wait::Identity,
    ] {
        let port = Port::new();
        let expected = match wait {
            Wait::Request => {
                port.rx.set(None);
                vec![CAPS]
            }
            Wait::Evaluation => {
                port.evaluation.set(None);
                vec![CAPS]
            }
            Wait::Transition => {
                port.hold_transition.set(true);
                vec![CAPS, ACCEPT]
            }
            Wait::Reject => {
                port.evaluation.set(Some(CapabilityResponse::Reject));
                vec![CAPS, REJECT]
            }
            Wait::Discovery => {
                port.unresponsive.set(true);
                vec![CAPS]
            }
            Wait::Identity => {
                port.event.set(Event::Discover(VdmHeaderStructured(0xff00_8001)));
                vec![CAPS, ACCEPT, PS_RDY, MessageType::Data(DataMessageType::VendorDefined)]
            }
            Wait::SinkCap => {
                port.event.set(Event::RequestSinkCapabilities);
                vec![
                    CAPS,
                    ACCEPT,
                    PS_RDY,
                    MessageType::Control(ControlMessageType::GetSinkCap),
                ]
            }
        };
        let mut source = port.source();
        let mut run = pin!(source.run());
        assert!(poll_once(run.as_mut()).is_pending());
        assert_eq!(port.messages(), expected);
        let at = match wait {
            Wait::Discovery => 150,
            Wait::Identity => 27,
            _ => 30,
        };
        NOW.set(at);
        port.reset.set(true);
        port.hold_transition.set(false);
        port.evaluation.set(Some(CapabilityResponse::Accept));
        port.event.set(Event::UpdatedSourceCapabilities);
        assert!(poll_once(run.as_mut()).is_pending());
        assert_eq!(port.messages(), expected);
        assert!(!port.reset.get());
        assert!(port.power_resets.borrow().is_empty());
        NOW.set(at + 30);
        assert!(poll_once(run.as_mut()).is_pending());
        assert_eq!(*port.power_resets.borrow(), [at + 30]);
        assert!(port.resets_sent.borrow().is_empty());
    }
}

#[test]
fn initial_discovery_can_continue_without_power_changes() {
    let port = Port::new();
    port.unresponsive.set(true);
    let mut source = port.source();
    let mut run = pin!(source.run());
    for i in 0..100 {
        NOW.set(i * 150);
        assert!(poll_once(run.as_mut()).is_pending());
    }
    assert_eq!(port.messages(), vec![CAPS; 100]);
    assert_eq!(port.transitions.get(), 0);
    assert!(port.resets_sent.borrow().is_empty());
    assert!(port.power_resets.borrow().is_empty());
    port.unresponsive.set(false);
    NOW.set(15000);
    assert!(poll_once(run.as_mut()).is_pending());
    assert_eq!(&port.messages()[100..], [CAPS, ACCEPT, PS_RDY]);
}

#[test]
fn failed_reoffer_soft_resets_then_bounds_recovery_across_repeated_offers() {
    let port = Port::new();
    let mut source = port.source();
    let mut run = pin!(source.run());
    assert!(poll_once(run.as_mut()).is_pending());
    port.unresponsive.set(true);
    port.event.set(Event::UpdatedSourceCapabilities);
    assert!(poll_once(run.as_mut()).is_pending());
    assert_eq!(port.messages(), [CAPS, ACCEPT, PS_RDY, CAPS, SOFT_RESET]);
    assert_eq!(port.tx.borrow().last().unwrap().message_id(), 0);
    for reset in [0, 5000, 10000] {
        for offset in [30, 180, 4999] {
            NOW.set(reset + offset);
            assert!(poll_once(run.as_mut()).is_pending());
            assert_eq!(port.messages().last(), Some(&CAPS));
        }
        assert_eq!(port.resets_sent.borrow().last(), Some(&reset));
        NOW.set(reset + 5000);
        let result = poll_once(run.as_mut());
        if reset == 10000 {
            assert!(matches!(result, Poll::Ready(Err(Error::ReconnectionRequired))));
        } else {
            assert!(result.is_pending());
        }
    }
    assert_eq!(*port.resets_sent.borrow(), [0, 5000, 10000]);
    assert_eq!(*port.power_resets.borrow(), [30, 5030, 10030]);
}

#[test]
fn acknowledged_offer_without_request_hard_resets_and_goodcrc_ends_recovery() {
    let port = Port::new();
    port.rx.set(None);
    let mut source = port.source();
    let mut run = pin!(source.run());
    assert!(poll_once(run.as_mut()).is_pending());
    NOW.set(30);
    assert!(poll_once(run.as_mut()).is_pending());
    assert_eq!(*port.resets_sent.borrow(), [30]);
    port.unresponsive.set(true);
    NOW.set(60);
    assert!(poll_once(run.as_mut()).is_pending());
    port.unresponsive.set(false);
    port.rx.set(Some(REQUEST));
    NOW.set(210);
    assert!(poll_once(run.as_mut()).is_pending());
    NOW.set(6000);
    assert!(poll_once(run.as_mut()).is_pending());
    assert_eq!(port.messages(), [CAPS, CAPS, CAPS, ACCEPT, PS_RDY]);
    assert_eq!(*port.resets_sent.borrow(), [30]);
}

#[test]
fn rejected_replacement_requires_reset_only_if_the_old_limit_is_unavailable() {
    for (rails, response, invalid) in [
        (vec![(5, 2000)], CapabilityResponse::Reject, true),
        (vec![(5, 2000), (20, 500)], CapabilityResponse::Wait, true),
        (vec![(5, 2000), (20, 1000)], CapabilityResponse::Reject, false),
    ] {
        let port = Port::new();
        let mut source = port.source();
        let mut run = pin!(source.run());
        assert!(poll_once(run.as_mut()).is_pending());
        *port.caps.borrow_mut() = offers(&rails);
        port.evaluation.set(Some(response));
        port.event.set(Event::UpdatedSourceCapabilities);
        assert!(poll_once(run.as_mut()).is_pending());
        let mut repeated = REQUEST;
        repeated[1] |= 2; // new MessageID, same RDO
        port.rx.set(Some(repeated));
        assert!(poll_once(run.as_mut()).is_pending());
        assert_eq!(port.messages(), [CAPS, ACCEPT, PS_RDY, CAPS, REJECT]);
        assert_eq!(port.resets_sent.borrow().len(), usize::from(invalid));
        assert_eq!(port.transitions.get(), 1);
    }
}

#[test]
fn only_a_new_request_displaces_a_pending_reoffer() {
    for duplicate in [true, false] {
        let port = Port::new();
        let mut source = port.source();
        let mut run = pin!(source.run());
        assert!(poll_once(run.as_mut()).is_pending());
        *port.caps.borrow_mut() = offers(&[(5, 3000)]);
        port.hold_tx.set(true);
        port.event.set(Event::UpdatedSourceCapabilities);
        assert!(poll_once(run.as_mut()).is_pending());
        let mut request = REQUEST;
        if !duplicate {
            request[1] |= 2;
        }
        port.rx.set(Some(request));
        port.results.borrow_mut().push_back(Err(DriverTxError::NotSent));
        port.hold_tx.set(false);
        assert!(poll_once(run.as_mut()).is_pending());
        let sent = port.tx.borrow();
        if duplicate {
            assert_eq!(port.messages(), [CAPS, ACCEPT, PS_RDY, CAPS, CAPS]);
            assert_eq!(sent[3].message_id(), sent[4].message_id());
        } else {
            assert_eq!(port.messages(), [CAPS, ACCEPT, PS_RDY, CAPS, ACCEPT, PS_RDY]);
            assert_eq!(sent[3].message_id() + 1, sent[4].message_id());
            assert_eq!(port.transitions.get(), 2);
        }
        assert!(port.resets_sent.borrow().is_empty());
    }
}

#[test]
fn a_ping_does_not_interrupt_but_a_soft_reset_restarts_the_exchange() {
    for (packet, id, response) in [(0x45, 1, CAPS), (0x4d, 0, ACCEPT)] {
        let port = Port::new();
        let mut source = port.source();
        let mut run = pin!(source.run());
        assert!(poll_once(run.as_mut()).is_pending());
        port.hold_tx.set(true);
        port.event.set(Event::UpdatedSourceCapabilities);
        assert!(poll_once(run.as_mut()).is_pending());
        port.rx.set(Some([packet, id << 1, 0, 0, 0, 0]));
        port.results.borrow_mut().push_back(Err(DriverTxError::NotSent));
        port.hold_tx.set(false);
        assert!(poll_once(run.as_mut()).is_pending());
        let sent = port.tx.borrow();
        assert_eq!(sent[4].message_type(), response);
        assert_eq!(
            sent[4].message_id(),
            if response == CAPS { sent[3].message_id() } else { 0 }
        );
        assert!(port.resets_sent.borrow().is_empty());
    }
}

#[test]
fn not_sent_reuses_id_without_resetting_a_connected_partner() {
    let port = Port::new();
    let mut source = port.source();
    let mut run = pin!(source.run());
    assert!(poll_once(run.as_mut()).is_pending());
    port.results.borrow_mut().push_back(Err(DriverTxError::NotSent));
    port.event.set(Event::UpdatedSourceCapabilities);
    assert!(poll_once(run.as_mut()).is_pending());
    assert_eq!(port.messages(), [CAPS, ACCEPT, PS_RDY, CAPS, CAPS]);
    assert_eq!(port.tx.borrow()[3].message_id(), port.tx.borrow()[4].message_id());
    assert!(port.resets_sent.borrow().is_empty());
}

#[test]
fn conflicting_request_roles_require_type_c_error_recovery() {
    let port = Port::new();
    port.rx.set(Some([0x62, 0x10, 0x64, 0x90, 0x01, 0x40]));
    assert!(matches!(
        poll_once(port.source().run()),
        Poll::Ready(Err(Error::ReconnectionRequired))
    ));
    assert_eq!(port.messages(), [CAPS]);
    assert_eq!(port.transitions.get(), 0);
    assert!(port.resets_sent.borrow().is_empty());
}

#[test]
fn pd2_revision_limits_requests_and_rejects_unsupported_messages() {
    let port = Port::new();
    let mut request = REQUEST;
    request[0] = 0x82; // higher revision than the source supports
    port.rx.set(Some(request));
    let mut source = port.source();
    let mut run = pin!(source.run());
    assert!(poll_once(run.as_mut()).is_pending());
    port.rx.set(Some([0x89, 0x02, 0, 0, 0, 0])); // DR_Swap
    assert!(poll_once(run.as_mut()).is_pending());
    assert_eq!(port.messages(), [CAPS, ACCEPT, PS_RDY, REJECT]);
    assert!(
        port.tx
            .borrow()
            .iter()
            .all(|header| matches!(header.spec_revision(), Ok(SpecificationRevision::R2_0)))
    );
}

#[test]
fn peer_reset_before_connection_retries_twice_then_waits_for_another_reset() {
    let port = Port::new();
    port.rx.set(None);
    port.unresponsive.set(true);
    let mut source = port.source();
    let mut run = pin!(source.run());
    assert!(poll_once(run.as_mut()).is_pending());
    port.reset.set(true);
    assert!(poll_once(run.as_mut()).is_pending());
    for now in [30, 5000, 5030, 10000, 10030, 15000, 20000] {
        NOW.set(now);
        assert!(poll_once(run.as_mut()).is_pending());
    }
    assert_eq!(*port.resets_sent.borrow(), [5000, 10000]);
    assert_eq!(*port.power_resets.borrow(), [30, 5030, 10030]);
    assert_eq!(port.transitions.get(), 0);
    port.reset.set(true);
    assert!(poll_once(run.as_mut()).is_pending());
    NOW.set(20030);
    assert!(poll_once(run.as_mut()).is_pending());
    NOW.set(25000);
    assert!(poll_once(run.as_mut()).is_pending());
    // Only a GoodCRC can replenish the reset budget during an attachment.
    assert_eq!(*port.resets_sent.borrow(), [5000, 10000]);
    port.reset.set(true);
    assert!(poll_once(run.as_mut()).is_pending());
    NOW.set(25030);
    port.unresponsive.set(false);
    port.rx.set(Some(REQUEST));
    assert!(poll_once(run.as_mut()).is_pending());
    assert_eq!(*port.resets_sent.borrow(), [5000, 10000]);
    assert_eq!(port.messages().last(), Some(&PS_RDY));
}

#[test]
fn received_reset_preempts_local_signaling_and_restarts_the_power_timer() {
    let port = Port::new();
    let mut source = port.source();
    source.state = State::HardReset;
    port.reset.set(true);
    let mut run = pin!(source.run());
    assert!(poll_once(run.as_mut()).is_pending());
    NOW.set(20);
    port.reset.set(true);
    assert!(poll_once(run.as_mut()).is_pending());
    NOW.set(30);
    assert!(poll_once(run.as_mut()).is_pending());
    assert!(port.power_resets.borrow().is_empty());
    NOW.set(50);
    assert!(poll_once(run.as_mut()).is_pending());
    assert_eq!(*port.power_resets.borrow(), [50]);
    assert!(port.resets_sent.borrow().is_empty());
}

#[test]
fn goodcrc_establishes_connection_and_resets_counters_before_an_explicit_contract() {
    let port = Port::new();
    port.evaluation.set(Some(CapabilityResponse::Reject));
    let mut source = port.source();
    source.state = State::SendCapabilities;
    source.caps_counter.set(49);
    source.hard_reset_counter.set(2);
    assert!(poll_once(source.run()).is_pending());
    assert!(matches!(source.state, State::WaitNewCapabilities));
    assert_eq!(source.caps_counter.value(), 0);
    assert_eq!(source.hard_reset_counter.value(), 0);

    port.event.set(Event::UpdatedSourceCapabilities);
    port.unresponsive.set(true);
    assert!(poll_once(source.run()).is_pending());
    assert_eq!(port.messages(), [CAPS, REJECT, CAPS, SOFT_RESET]);
    assert_eq!(*port.resets_sent.borrow(), [0]);
}

#[test]
fn fixed_contract_captures_the_negotiated_ceiling() {
    let caps = offers(&[(5, 3000)]);
    for (offer, expected) in [
        (0x1001_9000, 100), // 1 A operating, no maximum reported
        (0x1001_90c8, 200), // 1 A operating, 2 A maximum
        (0x1401_9190, 300), // 4 A demand with Capability Mismatch, capped at 3 A
        (0x1801_9032, 100), // 0.5 A minimum with GiveBack
    ] {
        let request = PowerSource::FixedVariableSupply(request::FixedVariableSupply(offer));
        assert_eq!(fixed_contract(&caps, &request).unwrap().raw_max_current(), expected);
    }
}

#[tokio::test]
async fn software_goodcrc_wait_exempts_only_goodcrc_from_the_role_check() {
    use crate::dummy::{DummyDriver, DummySourceDevice, DummyTimer, MAX_DATA_MESSAGE_SIZE};
    let mut source =
        Source::<DummyDriver<MAX_DATA_MESSAGE_SIZE>, DummyTimer, _>::new(DummyDriver::new(), DummySourceDevice, false)
            .with_revision(SpecificationRevision::R2_0);
    let layer = &mut source.protocol_layer;
    layer.driver().inject_received_data(&[0x61, 0]); // DFP GoodCRC
    layer
        .transmit_control_message(ControlMessageType::Accept)
        .await
        .unwrap();
    layer
        .driver()
        .inject_received_data(&[0x62, 0x10, 0x64, 0x90, 0x01, 0x40]);
    let result = layer.transmit_control_message(ControlMessageType::Accept).await;
    assert!(matches!(result, Err(ProtocolError::RxError(RxError::DataRoleConflict))));
    let result = layer.transmit_control_message(ControlMessageType::Accept).await;
    assert!(matches!(result, Err(ProtocolError::TransmitRetriesExceeded(3))));
}

#[test]
fn role_check_follows_data_swap_and_resets_to_dfp() {
    let port = Port::new();
    let mut source = port.source();
    source.state = State::DrpSwap(SwapState::Data(DataRoleSwap::Change));
    port.rx.set(Some([0x67, 0, 0, 0, 0, 0])); // DFP Get_Source_Cap
    let mut run = pin!(source.run());
    assert!(poll_once(run.as_mut()).is_pending());
    assert_eq!(port.tx.borrow()[0].port_data_role(), DataRole::Ufp);
    port.reset.set(true);
    assert!(poll_once(run.as_mut()).is_pending());
    NOW.set(30);
    assert!(poll_once(run.as_mut()).is_pending());
    assert_eq!(port.tx.borrow()[1].port_data_role(), DataRole::Dfp);
}

#[test]
fn no_response_deadline_does_not_cancel_a_driver_transmission() {
    let port = Port::new();
    let mut source = port.source();
    source.state = State::HardResetReceived;
    port.hold_tx.set(true);
    port.unresponsive.set(true);
    let mut run = pin!(source.run());
    for now in [0, 30, 5000] {
        NOW.set(now);
        assert!(poll_once(run.as_mut()).is_pending());
    }
    assert!(port.resets_sent.borrow().is_empty());
    NOW.set(5001);
    port.hold_tx.set(false);
    assert!(poll_once(run.as_mut()).is_pending());
    assert_eq!(*port.resets_sent.borrow(), [5001]);
    assert_eq!(port.messages(), [CAPS]);
}
