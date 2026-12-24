//! Policy engine for the implementation of a source.
use core::future::ready;
use core::marker::PhantomData;
use core::pin::pin;

use embassy_futures::select::{Either, Either3, select, select3};
use usbpd_traits::Driver;

use super::device_policy_manager::{CapabilityResponse, Event, Info, SourceDpm};
use crate::counters::Counter;
#[cfg(feature = "epr")]
pub(crate) mod epr;
#[cfg(feature = "epr")]
use self::epr::EprState;
#[cfg(feature = "epr")]
use crate::protocol_layer::message::data::epr_mode;
use crate::protocol_layer::message::data::request::PowerSource;
#[cfg(feature = "epr")]
use crate::protocol_layer::message::data::sink_capabilities::SinkCapabilities;
use crate::protocol_layer::message::data::source_capabilities::{
    FixedSupply, Kind, PowerDataObject, SourceCapabilities,
};
use crate::protocol_layer::message::data::vendor_defined::{VdmCommandType, VdmHeader, VdmHeaderStructured};
use crate::protocol_layer::message::data::{Data, PdoKind, request};
use crate::protocol_layer::message::extended::Extended;
#[cfg(feature = "epr")]
use crate::protocol_layer::message::extended::extended_control::ExtendedControlMessageType;
use crate::protocol_layer::message::header::{
    ControlMessageType, DataMessageType, ExtendedMessageType, Header, MessageType, SpecificationRevision,
};
use crate::protocol_layer::message::{Message, Payload};
use crate::protocol_layer::{ProtocolError, RxError, SourceProtocolLayer, TxError};
use crate::timers::{Timer, TimerType};
use crate::{Contract, DataRole, PolicyEngineResult, PowerRole, RunResult, SwapType};

#[cfg(test)]
mod recovery_tests;
#[cfg(all(test, feature = "epr"))]
mod tests;

/// A Hard Reset ends the PD connection but does not end the Type-C attachment
/// (PD 2.0 Fig. 8-43, notes 7 and 8).
#[derive(Debug, Clone, Copy, PartialEq)]
enum Connection {
    NeverConnected,
    Connected,
    PreviouslyConnected,
}

/// Source capability
#[derive(Debug, Clone, Copy, Default, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg(not(feature = "epr"))]
pub(crate) enum Mode {
    /// The classic mode of PD operation where explicit contracts are negotiaged using SPR (A)PDOs.
    #[default]
    Spr,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg(feature = "epr")]
pub(crate) enum Mode {
    /// The classic mode of PD operation where explicit contracts are negotiaged using SPR (A)PDOs.
    #[default]
    Spr,
    /// A Power Delivery mode of operation where maximum allowable voltage is 48 V.
    Epr,
}

/// Source states.
#[derive(Debug, Clone)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(crate) enum State {
    // States of the policy engine as given by specification.
    // PD 3.2 Sec. 8.3.3.2 Policy Engine Source Port State Diagram
    /// Default state at startup.
    Startup {
        role_swap: bool,
    },
    Discovery,
    SendCapabilities,
    NegotiateCapability(PowerSource),
    TransitionSupply(PowerSource),
    Ready,
    Disabled,
    CapabilityResponse(CapabilityResponse),
    HardReset,
    HardResetReceived,
    TransitionToDefault,
    GetSinkCap,
    Discover(VdmHeaderStructured),
    WaitNewCapabilities,
    /// PD 3.2 Sec. 8.3.3.3.11 source EPR keep-alive. Only used in EPR mode.
    #[cfg(feature = "epr")]
    EprKeepAlive,
    #[cfg(feature = "epr")]
    GiveSourceCap,
    /// 8.3.3.4 Source Port Soft Reset
    SendSoftReset,
    SoftReset,
    /// 8.3.3.6 Not Supported Message State
    SendNotSupported,
    NotSupportedReceived,
    /// 8.3.3.19 Dual-Role Port (DRP) States
    DrpSwap(SwapState),
    DrpGetSourceCap(Mode),
    DrpGiveSinkCap(Mode),
    /// 8.3.3.20 Vconn Swap
    VconnSwap {
        source: VcsSwapSource,
        state: VcsState,
    },
    /// 8.3.3.26 EPR States
    #[cfg(feature = "epr")]
    EprMode(EprState),
    /// Custom state to signal exit out of source to sink from a power swap
    PrSwapToSinkStartup,
    ErrorRecovery,
}

#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
/// Dual Role Port Swap States
pub(crate) enum SwapState {
    Data(DataRoleSwap),
    Power(PowerRoleSwap),
    FastPower(FastPowerRoleSwap),
}

#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
/// State during a Data Role Swap execution (for both directions)
pub(crate) enum DataRoleSwap {
    Evaluate,
    Accept,
    Change,
    Send,
    Reject,
}

#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
/// State during a Power Role Swap execution
pub(crate) enum PowerRoleSwap {
    Evaluate,
    Accept,
    TransitionToOff,
    AssertRd,
    WaitSourceOn,
    Send,
    Reject,
}

#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
/// State during a Fast Power Role Swap execution
pub(crate) enum FastPowerRoleSwap {
    Evaluate,
    Accept,
    TransitionToOff,
    AssertRd,
    WaitSourceOn,
}

#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(crate) enum VcsSwapSource {
    Message,
    #[cfg(feature = "epr")]
    Epr,
}

#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(crate) enum VcsState {
    SendSwap,
    EvaluateSwap,
    AcceptSwap,
    RejectSwap,
    WaitForVconn,
    TurnOffVconn,
    TurnOnVconn,
    SendPsRdy,
    // FIXME: For now, forcing a different state traversal, resulting in this being unused
    #[allow(unused)]
    VcsForceVconn,
}

/// Implementation of the source policy engine.
/// Per PD 3.2 Sec. 8.3.3.2.
#[derive(Debug)]
pub struct Source<DRIVER: Driver, TIMER: Timer, DPM: SourceDpm> {
    pub(crate) device_policy_manager: DPM,
    pub(crate) protocol_layer: SourceProtocolLayer<DRIVER, TIMER>,
    // Count unanswered reset attempts, regardless of which port initiated the first one.
    hard_reset_counter: Counter,
    pub(crate) caps_counter: Counter,
    connection: Connection,
    advertised: Option<SourceCapabilities>,
    fixed_contract: Option<FixedSupply>,
    pub(crate) state: State,

    pub(crate) dual_role: bool,
    pub(crate) vconn_source: bool,
    pub(crate) mode: Mode,
    pub(crate) contract: Contract,

    _timer: PhantomData<TIMER>,
}

/// Errors that can occur in the source policy engine state machine.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The port partner is unresponsive.
    PortPartnerUnresponsive,
    /// Entered ErrorRecovery mode. This requests a disconnect.
    ReconnectionRequired,
    /// A protocol error has occured.
    Protocol(ProtocolError),
}

impl From<ProtocolError> for Error {
    fn from(protocol_error: ProtocolError) -> Self {
        Error::Protocol(protocol_error)
    }
}

impl<DRIVER: Driver, TIMER: Timer, DPM: SourceDpm> Source<DRIVER, TIMER, DPM> {
    fn new_protocol_layer(driver: DRIVER) -> SourceProtocolLayer<DRIVER, TIMER> {
        let header = Header::new_template(DataRole::Dfp, PowerRole::Source, SpecificationRevision::R3_X);
        SourceProtocolLayer::new(driver, header)
    }

    /// Create a new source policy engine with a given `driver` and device policy manager (DPM).
    pub fn new(driver: DRIVER, device_policy_manager: DPM, role_swap: bool) -> Self {
        Self {
            device_policy_manager,
            protocol_layer: Self::new_protocol_layer(driver),
            hard_reset_counter: Counter::new(crate::counters::CounterType::HardResetRetry),
            caps_counter: Counter::new(crate::counters::CounterType::Caps),

            connection: if role_swap {
                Connection::Connected
            } else {
                Connection::NeverConnected
            },
            advertised: None,
            fixed_contract: None,
            state: State::Startup { role_swap },
            contract: Contract::default(),
            mode: Mode::default(),
            dual_role: false,
            vconn_source: true,

            _timer: PhantomData,
        }
    }

    /// Create a new source policy engine with dual role capabilities,
    /// with a given `driver` and device policy manager (DPM).
    pub fn new_dual_role(driver: DRIVER, device_policy_manager: DPM, role_swapped: bool) -> Self {
        let mut source = Self::new(driver, device_policy_manager, role_swapped);
        source.dual_role = true;
        if role_swapped {
            source.contract = Contract::Implicit;
        }
        source
    }

    /// Set the highest supported SOP revision before starting the source (default PD 3.x).
    pub fn with_revision(mut self, revision: SpecificationRevision) -> Self {
        self.protocol_layer.set_max_revision(revision);
        self
    }

    /// Consume the policy engine and return the inner PHY driver and DPM
    pub fn deconstruct(self) -> (DRIVER, DPM) {
        (self.protocol_layer.deconstruct(), self.device_policy_manager)
    }

    /// Set a new driver when re-attached.
    pub fn re_attach(&mut self, driver: DRIVER) {
        let revision = self.protocol_layer.max_revision();
        self.protocol_layer = Self::new_protocol_layer(driver);
        self.protocol_layer.set_max_revision(revision);
        self.connection = Connection::NeverConnected;
        self.hard_reset_counter.reset();
        self.state = State::Startup { role_swap: false };
    }

    /// Run a single step in the policy engine state machine.
    async fn run_step(&mut self) -> Result<PolicyEngineResult, Error> {
        match self.update_state().await {
            Ok(result) => Ok(result),
            Err(Error::Protocol(protocol_error)) => {
                let new_state = match (&self.mode, &self.state, protocol_error) {
                    // Both driver errors mean the partner initiated the reset, including during Accept.
                    (_, _, ProtocolError::RxError(RxError::HardReset) | ProtocolError::TxError(TxError::HardReset)) => {
                        Some(State::HardResetReceived)
                    }
                    (_, _, ProtocolError::RxError(RxError::DataRoleConflict)) => Some(State::ErrorRecovery),

                    // PD 2.0 Sec. 6.7.1: yield the first message of an AMS to the
                    // incoming message. Ready processes the parked packet first.
                    (
                        _,
                        State::SendCapabilities
                        | State::GetSinkCap
                        | State::Discover(_)
                        | State::DrpGetSourceCap(_)
                        | State::DrpSwap(SwapState::Data(DataRoleSwap::Send))
                        | State::DrpSwap(SwapState::Power(PowerRoleSwap::Send))
                        | State::VconnSwap {
                            state: VcsState::SendSwap,
                            ..
                        },
                        ProtocolError::TxError(TxError::Interrupted),
                    ) => Some(State::Ready),

                    // Handle when soft reset is signaled by the driver itself.
                    (_, _, ProtocolError::RxError(RxError::SoftReset)) => Some(State::SoftReset),

                    // Per PD 3.2 Sec. 8.3.3.4.1.1: A SenderResponseTimer timeout during the
                    // Soft Reset process transitions to Hard Reset.
                    (_, State::SendSoftReset, ProtocolError::RxError(RxError::ReceiveTimeout)) => {
                        Some(State::HardReset)
                    }

                    // Per PD 3.2 Sec. 8.3.3.2.3: A SenderResponseTimer timeout mandates Hard Reset.
                    (_, State::SendCapabilities, ProtocolError::RxError(RxError::ReceiveTimeout)) => {
                        Some(State::HardReset)
                    }

                    // Per PD 3.2 Sec. 8.3.3.19.1.5/8.3.3.19.3.7: Swap Request response timeout
                    // transitions to Ready.
                    (
                        _,
                        State::DrpSwap(SwapState::Data(DataRoleSwap::Send))
                        | State::DrpSwap(SwapState::Power(PowerRoleSwap::Send)),
                        ProtocolError::RxError(RxError::ReceiveTimeout),
                    ) => Some(State::Ready),

                    // Per PD 3.2 Sec. 8.3.3.20.5: A VCONNOnTimer timeout transitions to Hard Reset.
                    (
                        _,
                        State::VconnSwap {
                            state: VcsState::WaitForVconn,
                            ..
                        },
                        ProtocolError::RxError(RxError::ReceiveTimeout),
                    ) => Some(State::HardReset),

                    // Per PD 3.2 Sec. 6.3.13: If the Soft_Reset Message fails, a Hard Reset shall be initiated.
                    // This handles the case where we're trying to send/receive a soft reset and it fails.
                    (
                        _,
                        State::SoftReset | State::SendSoftReset,
                        ProtocolError::TransmitRetriesExceeded(_) | ProtocolError::TxError(TxError::Interrupted),
                    ) => Some(State::HardReset),

                    // Only a source without a current PD connection returns to Discovery.
                    // On an established link the ordinary transmission error path sends Soft_Reset.
                    (_, State::SendCapabilities, ProtocolError::TransmitRetriesExceeded(_))
                        if self.connection != Connection::Connected =>
                    {
                        Some(State::Discovery)
                    }

                    // PowerSwap:     Per PD 3.2 Sec. 8.3.3.19.3.6, the Policy Engine shall transition to ErrorRecovery on RxTimeout or TxSendFail
                    // FastPowerSwap: Per PD 3.2 Sec. 8.3.3.19.5.6, the Policy Engine shall transition to ErrorRecovery on RxTimeout or TxSendFail
                    (
                        _,
                        State::DrpSwap(SwapState::Power(PowerRoleSwap::WaitSourceOn))
                        | State::DrpSwap(SwapState::FastPower(FastPowerRoleSwap::WaitSourceOn)),
                        ProtocolError::RxError(RxError::ReceiveTimeout) | ProtocolError::TransmitRetriesExceeded(_),
                    ) => Some(State::ErrorRecovery),

                    // Per PD 3.2 Sec. 8.3.3.2.5: When any Protocol Error occurs, transition to Hard Reset
                    (
                        _,
                        State::TransitionSupply(_) | State::DrpSwap(SwapState::FastPower(FastPowerRoleSwap::Accept)),
                        _,
                    ) => Some(State::HardReset),

                    // Unexpected messages indicate a protocol error and demand a soft reset.
                    // Per PD 3.2 Sec. 6.8.1, Tab. 6.72 (for non-power-transitioning states).
                    // Note: This must come AFTER TransitionSupply check above.
                    (_, _, ProtocolError::UnexpectedMessage | ProtocolError::TxError(TxError::Interrupted)) => {
                        Some(State::SendSoftReset)
                    }

                    // Per PD 3.2 Tab. 6.72: Unsupported messages in Ready state get Not_Supported response.
                    (_, State::Ready, ProtocolError::RxError(RxError::UnsupportedMessage)) => {
                        Some(State::SendNotSupported)
                    }

                    // Per PD 3.2 Sec. 6.6.9.1: Transmission failure (no GoodCRC after retries) triggers Soft Reset.
                    // Note: If we're in SoftReset/SendSoftReset state, this is caught above and escalates to Hard Reset.
                    (_, _, ProtocolError::TransmitRetriesExceeded(_)) => Some(State::SendSoftReset),

                    // Unhandled protocol errors - log and continue.
                    (_, _, error) => {
                        error!("Protocol error {:?} in source state transition", error);
                        None
                    }
                };

                if let Some(state) = new_state {
                    self.state = state
                }

                Ok(PolicyEngineResult::Continue)
            }
            Err(err) => {
                error!("Unrecoverable error {:?} in source state transition", err);
                Err(err)
            }
        }
    }

    /// Run the source's state machine continuously.
    ///
    /// The loop is only broken for unrecoverable errors, for example if the port partner is unresponsive.
    pub async fn run(&mut self) -> Result<RunResult, Error> {
        // Keep one timer across the return to default, Startup and every unanswered offer.
        // Only Discovery (a cancellation-safe sleep) may be interrupted by this deadline.
        // Finish driver I/O and check at state boundaries everywhere else.
        let mut no_response = pin!(None);
        loop {
            if matches!(self.state, State::HardReset | State::HardResetReceived) {
                no_response.set(Some(TimerType::get_timer::<TIMER>(TimerType::NoResponse)));
            } else if self.connection == Connection::Connected {
                no_response.set(None);
            }

            if let Some(deadline) = no_response.as_mut().as_pin_mut() {
                let expired = if matches!(self.state, State::Discovery) {
                    match select(self.run_step(), deadline).await {
                        Either::First(result) => {
                            result?;
                            continue;
                        }
                        Either::Second(()) => true,
                    }
                } else {
                    // Start even a lazy Timer implementation on entry to Hard Reset.
                    matches!(select(deadline, ready(())).await, Either::First(()))
                };
                if expired {
                    no_response.set(None);
                    // PD 2.0 Sec. 6.5.7: allow nHardResetCount additional resets after
                    // the first one. A new received signal alone never consumes a retry.
                    self.state = if self.hard_reset_counter.value() < self.hard_reset_counter.max_value() {
                        // Keep the counter saturated until GoodCRC or a new attachment.
                        _ = self.hard_reset_counter.increment();
                        State::HardReset
                    } else if self.connection == Connection::PreviouslyConnected {
                        State::ErrorRecovery
                    } else {
                        State::Disabled
                    };
                    continue;
                }
            }

            if let PolicyEngineResult::Exit(run_result) = self.run_step().await? {
                return Ok(run_result);
            }
        }
    }

    async fn update_state(&mut self) -> Result<PolicyEngineResult, Error> {
        trace!("State: {:?}", &self.state);
        let new_state = match &self.state {
            // PD 3.2 Sec. 8.3.3.2.1 (PE_SR_Startup):
            State::Startup { role_swap } => {
                if !role_swap {
                    self.contract = Contract::default();
                }
                self.mode = Default::default();
                self.advertised = None;
                self.fixed_contract = None;
                self.protocol_layer.reset();
                self.caps_counter.reset();

                if *role_swap {
                    self.protocol_layer
                        .until_hard_reset(TimerType::get_timer::<TIMER>(TimerType::SwapSourceStart))
                        .await?;
                }

                self.protocol_layer.wait_for_vbus().await;

                State::SendCapabilities
            }
            // PD 3.2 Sec. 8.3.3.2.2 (PE_SRC_Discovery):
            State::Discovery => {
                self.protocol_layer
                    .until_hard_reset(TimerType::get_timer::<TIMER>(TimerType::SourceCapability))
                    .await?;
                if !DPM::CONTINUE_DISCOVERY && self.caps_counter.value() == self.caps_counter.max_value() {
                    State::Disabled
                } else {
                    State::SendCapabilities
                }
            }
            // PD 3.2 Sec. 8.3.3.2.3 (PE_SRC_Send_Capabilities):
            State::SendCapabilities => self.send_capabilities(true).await?,
            // PD 3.2 Sec. 8.3.3.2.4 (PE_SRC_Negotiate_Capability):
            State::NegotiateCapability(power_request) => {
                // FIXME: This should be done in the protocol layer
                // If the request is Unknown, attempt to match to its PDO to determine the Kind & re-type the request
                let power_request = match *power_request {
                    PowerSource::Unknown(u) => match self.advertised.at_object_position(u.object_position()) {
                        Some(q) => match q {
                            Kind::FixedSupply | Kind::VariableSupply => {
                                request::PowerSource::FixedVariableSupply(request::FixedVariableSupply(u.0))
                            }
                            Kind::Battery => request::PowerSource::Battery(request::Battery(u.0)),
                            Kind::Pps => request::PowerSource::Pps(request::Pps(u.0)),
                            Kind::Avs => request::PowerSource::Avs(request::Avs(u.0)),
                        },
                        None => {
                            trace!("Could not match Unknown Power Request to a PDO!");
                            *power_request
                        }
                    },
                    _ => *power_request,
                };

                let response = self
                    .protocol_layer
                    .until_hard_reset(self.device_policy_manager.evaluate_request(&power_request))
                    .await?;

                match response {
                    CapabilityResponse::Accept => State::TransitionSupply(power_request),
                    _ => State::CapabilityResponse(response),
                }
            }
            // PD 3.2 Sec. 8.3.3.2.5 (PE_SRC_Transition_Supply):
            State::TransitionSupply(power_request) => {
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::Accept)
                    .await?;

                self.contract = Contract::TransitionToExplicit;
                self.protocol_layer
                    .until_hard_reset(self.device_policy_manager.transition_power(power_request))
                    .await?
                    .map_err(|_| Error::PortPartnerUnresponsive)?;

                self.protocol_layer
                    .transmit_control_message(ControlMessageType::PsRdy)
                    .await?;

                self.contract = Contract::Explicit(*power_request);
                self.fixed_contract = self
                    .advertised
                    .as_ref()
                    .and_then(|caps| fixed_contract(caps, power_request));
                State::Ready
            }
            // PD 3.2 Sec. 8.3.3.2.6 (PE_SRC_Ready):
            State::Ready => {
                // FIXME: Entry: source shall notify the protocol layer of the end of the Atomic Message Sequence (AMS)
                // FIXME: Exit: If source is initiating an AMS, notify the protocol layer that the first message in an AMS will follow

                // FIXME: Entry: The DiscoverIdentityTimer is run when this is a Vconn Source and a PD Connection w/ a Cable Plug needs
                // to be established, i.e., no GoodCrc Message has yet been received in response to a Discover Identity Command.
                let discover_identity_fut = async { core::future::pending::<()>().await };

                // Entry: If current Explicit Contract is for an SPR PPS APDO, then run the SourcePPSCommTimer
                let pps_periodic_fut = async {
                    let power_source = match self.contract {
                        Contract::Explicit(power_source) => Some(power_source),
                        _ => None,
                    };

                    match power_source {
                        Some(PowerSource::Pps(_)) => TimerType::get_timer::<TIMER>(TimerType::SourcePPSComm).await,
                        _ => core::future::pending().await,
                    }
                };

                // Entry: If current Explicit Contract is for EPR Mode, then run the SourceEPRKeepAliveTimer
                #[cfg(feature = "epr")]
                let epr_keep_alive_fut = async {
                    match self.mode {
                        Mode::Epr => TimerType::get_timer::<TIMER>(TimerType::SourceEPRKeepAlive).await,
                        Mode::Spr => core::future::pending().await,
                    }
                };
                #[cfg(not(feature = "epr"))]
                let epr_keep_alive_fut = async { core::future::pending::<TimerType>().await };

                let timers_fut = async { select3(discover_identity_fut, pps_periodic_fut, epr_keep_alive_fut).await };

                match select3(
                    self.protocol_layer.receive_message(),
                    self.device_policy_manager.get_event(),
                    timers_fut,
                )
                .await
                {
                    Either3::First(message) => {
                        let message = message?;
                        self.match_message_to_state(message).await?
                    }

                    Either3::Second(dpm_event) => match dpm_event {
                        Event::None => State::Ready,
                        Event::UpdatedSourceCapabilities => State::SendCapabilities,
                        Event::Discover(request) => State::Discover(request),
                        Event::RequestSinkCapabilities => State::GetSinkCap,
                        Event::RequestSourceCapabilities => State::DrpGetSourceCap(Mode::Spr),
                        #[cfg(feature = "epr")]
                        Event::RequestEprSourceCapabilities => State::DrpGetSourceCap(Mode::Epr),
                        #[cfg(feature = "epr")]
                        Event::ExitEprMode => State::EprMode(EprState::SendExit),
                        Event::RequestVconnSwap => State::VconnSwap {
                            source: VcsSwapSource::Message,
                            state: VcsState::SendSwap,
                        },
                        Event::RequestDataRoleSwap => State::DrpSwap(SwapState::Data(DataRoleSwap::Send)),
                        Event::RequestPowerRoleSwap => State::DrpSwap(SwapState::Power(PowerRoleSwap::Send)),
                    },

                    Either3::Third(timeout_source) => match timeout_source {
                        // DiscoverIdentity Timeout
                        Either3::First(_) => State::HardReset,
                        // PPS Periodic Timeout
                        Either3::Second(_) => State::HardReset,
                        // EPR Keep Alive Timeout
                        Either3::Third(_) => State::HardReset,
                    },
                }
            }
            // PD 3.2 Sec. 8.3.3.2.7 (PE_SRC_Disabled):
            State::Disabled => {
                // Both startup and reset recovery already supply default power. Do not
                // fabricate a Request or start a new supply transition.
                loop {
                    if let Err(ProtocolError::RxError(RxError::HardReset)) = self.protocol_layer.receive_message().await
                    {
                        break State::HardResetReceived;
                    }
                }
            }
            // PD 3.2 Sec. 8.3.3.2.8 (PE_SRC_Capability_Response):
            State::CapabilityResponse(response) => {
                // PD 2.0 Fig. 8-43 note 5: compare negotiated values, not PDO positions.
                let invalid = match (&self.advertised, self.fixed_contract) {
                    (Some(caps), Some(contract)) => !caps.pdos().iter().any(|pdo| match pdo {
                        PowerDataObject::FixedSupply(supply) => {
                            supply.raw_voltage() == contract.raw_voltage()
                                && supply.raw_max_current() >= contract.raw_max_current()
                        }
                        _ => false,
                    }),
                    _ => false,
                };
                let message_type = match response {
                    CapabilityResponse::Reject => ControlMessageType::Reject,
                    CapabilityResponse::Wait if invalid => ControlMessageType::Reject,
                    CapabilityResponse::Wait => ControlMessageType::Wait,
                    _ => unreachable!(), // `Accept` does not go to this state
                };
                self.protocol_layer.transmit_control_message(message_type).await?;

                match self.contract {
                    Contract::Explicit(_) if invalid => State::HardReset,
                    Contract::Explicit(_) => State::Ready,
                    _ => State::WaitNewCapabilities,
                }
            }
            // PD 3.2 Sec. 8.3.3.2.9-10 (PE_SRC_Hard_Reset and PE_SRC_Hard_Reset_Received).
            State::HardReset | State::HardResetReceived => {
                if matches!(self.state, State::HardReset) {
                    self.protocol_layer.hard_reset().await?;
                }
                if self.connection == Connection::Connected {
                    self.connection = Connection::PreviouslyConnected;
                }
                self.protocol_layer
                    .until_hard_reset(TimerType::get_timer::<TIMER>(TimerType::PSHardReset))
                    .await?;
                State::TransitionToDefault
            }
            // PD 3.2 Sec. 8.3.3.2.11 (PE_SRC_Transition_to_default):
            State::TransitionToDefault => {
                let restore_role = matches!(self.protocol_layer.header().port_data_role(), DataRole::Ufp);
                let dpm = &mut self.device_policy_manager;
                self.protocol_layer
                    .until_hard_reset(async {
                        if restore_role {
                            dpm.swap_data_role(DataRole::Dfp).await;
                        }
                        dpm.drive_vconn(false).await?;
                        dpm.hard_reset().await?;
                        dpm.drive_vconn(true).await
                    })
                    .await?
                    .map_err(|_| Error::PortPartnerUnresponsive)?;
                self.protocol_layer.set_data_role(DataRole::Dfp);
                self.vconn_source = true;
                State::Startup { role_swap: false }
            }
            State::Discover(request) => {
                let request = *request;
                self.protocol_layer.transmit_vdm_request(request).await?;
                let response = self.query_response(TimerType::VDMResponse).await?;
                let mut next = State::Ready;
                let result = match response {
                    Some(Message {
                        payload: Some(Payload::Data(Data::VendorDefined((VdmHeader::Structured(reply), data)))),
                        ..
                    }) if matches_discovery(request, reply) => Some((reply, data)),
                    Some(message)
                        if message.header.message_type() != MessageType::Data(DataMessageType::VendorDefined) =>
                    {
                        next = self.match_message_to_state(message).await?;
                        None
                    }
                    _ => None,
                };
                self.protocol_layer
                    .until_hard_reset(self.device_policy_manager.inform(Info::Discovery(result)))
                    .await?;
                next
            }
            // PD 3.2 Sec. 8.3.3.2.12 (PE_SRC_Get_Sink_Cap):
            State::GetSinkCap => {
                // Due to request from DPM, request capabilities from Attached Sink
                match self.mode {
                    Mode::Spr => {
                        self.protocol_layer
                            .transmit_control_message(ControlMessageType::GetSinkCap)
                            .await?
                    }
                    #[cfg(feature = "epr")]
                    Mode::Epr => {
                        self.protocol_layer
                            .transmit_extended_control_message(ExtendedControlMessageType::EprGetSinkCap)
                            .await?
                    }
                }

                let message = self.query_response(TimerType::SenderResponse).await?;
                let mut next = State::Ready;
                let response = match message {
                    Some(Message {
                        payload: Some(Payload::Data(Data::SinkCapabilities(caps))),
                        ..
                    }) if self.mode == Mode::Spr => Some(caps),
                    #[cfg(feature = "epr")]
                    Some(Message {
                        payload: Some(Payload::Extended(Extended::EprSinkCapabilities(pdos))),
                        ..
                    }) if self.mode == Mode::Epr => Some(SinkCapabilities(pdos)),
                    Some(other) => {
                        next = self.match_message_to_state(other).await?;
                        None
                    }
                    None => None,
                };

                let info = match self.mode {
                    Mode::Spr => Info::SprSinkCapabilities(response),
                    #[cfg(feature = "epr")]
                    Mode::Epr => Info::EprSinkCapabilities(response),
                };
                self.protocol_layer
                    .until_hard_reset(self.device_policy_manager.inform(info))
                    .await?;

                next
            }
            // PD 3.2 Sec. 8.3.3.2.13 (PE_SRC_Wait_New_Capabilities):
            State::WaitNewCapabilities => loop {
                match select(
                    self.protocol_layer.receive_message(),
                    self.device_policy_manager.get_event(),
                )
                .await
                {
                    Either::First(message) => {
                        message?;
                    }
                    Either::Second(Event::UpdatedSourceCapabilities) => break State::SendCapabilities,
                    Either::Second(_) => (),
                }
            },
            // PD 3.2 Sec. 8.3.3.2.14 (PE_SRC_EPR_Keep_Alive):
            //
            // Per PD 3.2 Sec. 6.5.14.4, a Source operating in EPR Mode responds to a received `EPR_KeepAlive` Message with
            // an `EPR_KeepAlive_Ack` Message.
            #[cfg(feature = "epr")]
            State::EprKeepAlive => {
                self.protocol_layer
                    .transmit_extended_control_message(ExtendedControlMessageType::EprKeepAliveAck)
                    .await?;
                State::Ready
            }
            // PD 3.2 Sec. 8.3.3.2.15 (PE_SRC_Give_Source_Cap):
            #[cfg(feature = "epr")]
            State::GiveSourceCap => self.send_capabilities(false).await?,

            // PD 3.2 Sec. 8.3.3.4 SOP Soft Reset & Protocol Error
            // PD 3.2 Sec. 8.3.3.4.1.1 (PE_SRC_Send_Soft_Reset)
            State::SendSoftReset => {
                // Soft reset the protocol layer and send a SoftReset message
                self.protocol_layer.reset();
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::SoftReset)
                    .await?;

                // Wait for an Accept message
                self.protocol_layer
                    .receive_message_type(
                        &[MessageType::Control(ControlMessageType::Accept)],
                        TimerType::SenderResponse,
                    )
                    .await?;

                State::SendCapabilities
            }
            // PD 3.2 Sec. 8.3.3.4.1.2 (PE_SRC_Soft_Reset)
            State::SoftReset => {
                self.protocol_layer.reset();
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::Accept)
                    .await?;

                State::SendCapabilities
            }

            // PD 3.2 Sec. 8.3.3.6 Not Supported Message
            // PD 3.2 Sec. 8.3.3.6.1.1 (PE_SRC_Not_Supported):
            State::SendNotSupported => {
                let response = match self.protocol_layer.header().spec_revision() {
                    Ok(SpecificationRevision::R3_X) => ControlMessageType::NotSupported,
                    _ => ControlMessageType::Reject,
                };
                self.protocol_layer.transmit_control_message(response).await?;

                State::Ready
            }
            // PD 3.2 Sec. 8.3.3.6.1.2 (PE_SRC_Not_Supported_Received):
            State::NotSupportedReceived => {
                self.protocol_layer
                    .until_hard_reset(self.device_policy_manager.inform(Info::NotSupportedReceived))
                    .await?;
                State::Ready
            }

            // PD 3.2 Sec. 8.3.3.19 Dual-Role Port States
            State::DrpSwap(swap_state) => match swap_state {
                SwapState::Data(dr) => self.execute_data_role_swap_state(*dr).await?,
                SwapState::Power(pr) => self.execute_power_role_swap_state(*pr).await?,
                SwapState::FastPower(fpr) => self.execute_fast_power_role_swap_state(*fpr).await?,
            },
            // PD 3.2 Sec. 8.3.3.19.7.1 (PE_DR_SRC_Get_Source_Cap):
            State::DrpGetSourceCap(mode) => {
                let result = match mode {
                    Mode::Spr => self.get_source_capabilities().await,
                    #[cfg(feature = "epr")]
                    Mode::Epr => self.get_epr_source_capabilities().await,
                };

                let caps = match result {
                    Ok(caps) => Some(caps),
                    Err(err) => match err {
                        Error::Protocol(ProtocolError::RxError(RxError::ReceiveTimeout)) => None,
                        _ => return Err(err),
                    },
                };

                self.protocol_layer
                    .until_hard_reset(self.device_policy_manager.inform(Info::RemoteSourceCapabilities(caps)))
                    .await?;
                State::Ready
            }
            // PD 3.2 Sec. 8.3.3.19.8.1 (PE_DR_SRC_Give_Sink_Cap):
            State::DrpGiveSinkCap(mode) => {
                let sink_caps = self
                    .protocol_layer
                    .until_hard_reset(self.device_policy_manager.sink_capabilities())
                    .await?;

                match mode {
                    Mode::Spr => {
                        self.protocol_layer.transmit_sink_capabilities(sink_caps).await?;
                    }
                    #[cfg(feature = "epr")]
                    Mode::Epr => {
                        self.protocol_layer.transmit_epr_sink_capabilities(sink_caps).await?;
                    }
                }
                State::Ready
            }

            // Custom State - Exit source running and signal to program to begin Sink
            State::PrSwapToSinkStartup => {
                return Ok(PolicyEngineResult::Exit(RunResult::SwapToSink));
            }

            // PD 3.2 Sec. 8.3.3.20 Source Vconn Swap
            State::VconnSwap { source, state } => self.execute_vconn_swap_state(*source, *state).await?,

            // PD 3.2 Sec. 8.3.3.26 EPR States
            // FIXME: Source EPR
            #[cfg(feature = "epr")]
            State::EprMode(state) => self.execute_epr_state(*state).await?,

            // PD 3.2 Sec. 8.3.3.28.1
            State::ErrorRecovery => {
                error!("Entered Error Recovery state! Reconnection required.");
                Err(Error::ReconnectionRequired)?
            }
        };

        self.state = new_state;

        Ok(PolicyEngineResult::Continue)
    }

    /// 8.3.3.19.1 DFP to UFP Data Role Swap, 8.3.3.19.2 UFP to DFP Data Role Swap
    async fn execute_data_role_swap_state(&mut self, state: DataRoleSwap) -> Result<State, Error> {
        match state {
            // PD 3.2 Sec. 8.3.3.19.1.2 (PE_DRS_DFP_UFP_Evaluate_Swap, PE_DRS_UFP_DFP_Evaluate_Swap):
            DataRoleSwap::Evaluate => match self
                .protocol_layer
                .until_hard_reset(self.device_policy_manager.evaluate_swap_request(SwapType::Data))
                .await?
            {
                true => Ok(State::DrpSwap(SwapState::Data(DataRoleSwap::Accept))),
                false => Ok(State::DrpSwap(SwapState::Data(DataRoleSwap::Reject))),
            },
            // PD 3.2 Sec. 8.3.3.19.1.3 (PE_DRS_DFP_UFP_Accept_Swap, PE_DRS_UFP_DFP_Accept_Swap):
            DataRoleSwap::Accept => {
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::Accept)
                    .await?;
                Ok(State::DrpSwap(SwapState::Data(DataRoleSwap::Change)))
            }
            // PD 3.2 Sec. 8.3.3.19.1.4 (PE_DRS_DFP_UFP_Change_to_UFP_Swap, PE_DRS_UFP_DFP_Change_to_DFP_Swap):
            DataRoleSwap::Change => {
                let new_role = DataRole::from(!bool::from(self.protocol_layer.header().port_data_role()));
                self.protocol_layer
                    .until_hard_reset(self.device_policy_manager.swap_data_role(new_role))
                    .await?;
                self.protocol_layer.set_data_role(new_role);
                Ok(State::Ready)
            }
            // PD 3.2 Sec. 8.3.3.19.1.5 (PE_DRS_DFP_UFP_Send_Swap, PE_DRS_UFP_DFP_Send_Swap):
            DataRoleSwap::Send => {
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::DrSwap)
                    .await?;

                let message = self
                    .protocol_layer
                    .receive_message_type(
                        &[
                            MessageType::Control(ControlMessageType::Accept),
                            MessageType::Control(ControlMessageType::Reject),
                            MessageType::Control(ControlMessageType::Wait),
                        ],
                        TimerType::SenderResponse,
                    )
                    .await?;

                match message.header.message_type() {
                    MessageType::Control(ControlMessageType::Accept) => {
                        Ok(State::DrpSwap(SwapState::Data(DataRoleSwap::Change)))
                    }

                    MessageType::Control(ControlMessageType::Reject)
                    | MessageType::Control(ControlMessageType::Wait) => Ok(State::Ready),

                    _ => Err(Error::Protocol(ProtocolError::UnexpectedMessage)),
                }
            }
            // PD 3.2 Sec. 8.3.3.19.1.6 (PE_DRS_DFP_UFP_Reject_Swap, PE_DRS_UFP_DFP_Reject_Swap):
            DataRoleSwap::Reject => {
                // FIXME: Wait Message logic
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::Reject)
                    .await?;
                Ok(State::Ready)
            }
        }
    }

    /// 8.3.3.19.3 Source to Sink Power Role Swap
    async fn execute_power_role_swap_state(&mut self, state: PowerRoleSwap) -> Result<State, Error> {
        match state {
            // PD 3.2 Sec. 8.3.3.19.3.2 (PE_PRS_SRC_SNK_Evaluate_Swap):
            PowerRoleSwap::Evaluate => match self
                .protocol_layer
                .until_hard_reset(self.device_policy_manager.evaluate_swap_request(SwapType::Power))
                .await?
            {
                true => Ok(State::DrpSwap(SwapState::Power(PowerRoleSwap::Accept))),
                false => Ok(State::DrpSwap(SwapState::Power(PowerRoleSwap::Reject))),
            },
            // PD 3.2 Sec. 8.3.3.19.3.3 (PE_PRS_SRC_SNK_Accept_Swap):
            PowerRoleSwap::Accept => {
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::Accept)
                    .await?;
                Ok(State::DrpSwap(SwapState::Power(PowerRoleSwap::TransitionToOff)))
            }
            // PD 3.2 Sec. 8.3.3.19.3.4 (PE_PRS_SRC_SNK_Transition_to_off):
            PowerRoleSwap::TransitionToOff => {
                self.protocol_layer
                    .until_hard_reset(self.device_policy_manager.disable())
                    .await?;
                Ok(State::DrpSwap(SwapState::Power(PowerRoleSwap::AssertRd)))
            }
            // PD 3.2 Sec. 8.3.3.19.3.5 (PE_PRS_SRC_SNK_Assert_Rd):
            PowerRoleSwap::AssertRd => {
                self.protocol_layer
                    .until_hard_reset(self.device_policy_manager.cc_sink())
                    .await?;
                Ok(State::DrpSwap(SwapState::Power(PowerRoleSwap::WaitSourceOn)))
            }
            // PD 3.2 Sec. 8.3.3.19.3.6 (PE_PRS_SRC_SNK_Wait_Source_on):
            PowerRoleSwap::WaitSourceOn => {
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::PsRdy)
                    .await?;

                self.protocol_layer
                    .receive_message_type(
                        &[MessageType::Control(ControlMessageType::PsRdy)],
                        TimerType::PSSourceOnSpr,
                    )
                    .await?;

                Ok(State::PrSwapToSinkStartup)
            }
            // PD 3.2 Sec. 8.3.3.19.3.7 (PE_PRS_SRC_SNK_Send_Swap):
            PowerRoleSwap::Send => {
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::PrSwap)
                    .await?;

                let message = self
                    .protocol_layer
                    .receive_message_type(
                        &[
                            MessageType::Control(ControlMessageType::Accept),
                            MessageType::Control(ControlMessageType::Reject),
                            MessageType::Control(ControlMessageType::Wait),
                        ],
                        TimerType::SenderResponse,
                    )
                    .await?;

                match message.header.message_type() {
                    MessageType::Control(ControlMessageType::Accept) => {
                        Ok(State::DrpSwap(SwapState::Power(PowerRoleSwap::TransitionToOff)))
                    }

                    MessageType::Control(ControlMessageType::Reject)
                    | MessageType::Control(ControlMessageType::Wait) => Ok(State::Ready),

                    _ => Err(Error::Protocol(ProtocolError::UnexpectedMessage)),
                }
            }
            // PD 3.2 Sec. 8.3.3.18.3.8 (PE_PRS_SRC_SNK_Reject_Swap):
            PowerRoleSwap::Reject => {
                // FIXME: Wait Message logic
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::Reject)
                    .await?;
                Ok(State::Ready)
            }
        }
    }

    /// 8.3.3.19.5 Source to Sink Fast Role Swap
    async fn execute_fast_power_role_swap_state(&mut self, state: FastPowerRoleSwap) -> Result<State, Error> {
        match state {
            // PD 3.2 Sec. 8.3.3.19.5.2 (PE_FRS_SRC_SNK_Evaluate_Swap):
            FastPowerRoleSwap::Evaluate => match self
                .protocol_layer
                .until_hard_reset(self.device_policy_manager.fr_swap_signaled())
                .await?
            {
                true => Ok(State::DrpSwap(SwapState::FastPower(FastPowerRoleSwap::Accept))),
                false => Ok(State::HardReset),
            },
            // PD 3.2 Sec. 8.3.3.19.5.3 (PE_FRS_SRC_Accept):
            FastPowerRoleSwap::Accept => {
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::Accept)
                    .await?;
                Ok(State::DrpSwap(SwapState::FastPower(FastPowerRoleSwap::TransitionToOff)))
            }
            // PD 3.2 Sec. 8.3.3.19.5.4 (PE_FRS_SRC_Transition_to_off):
            FastPowerRoleSwap::TransitionToOff => {
                self.protocol_layer
                    .until_hard_reset(self.device_policy_manager.discharge_vbus())
                    .await?;
                Ok(State::DrpSwap(SwapState::FastPower(FastPowerRoleSwap::AssertRd)))
            }
            // PD 3.2 Sec. 8.3.3.19.5.5 (PE_FRS_SRC_Assert_Rd):
            FastPowerRoleSwap::AssertRd => {
                self.protocol_layer
                    .until_hard_reset(self.device_policy_manager.cc_sink())
                    .await?;
                Ok(State::DrpSwap(SwapState::FastPower(FastPowerRoleSwap::WaitSourceOn)))
            }
            // PD 3.2 Sec. 8.3.3.19.5.6 (PE_FRS_SRC_Wait_Source_on):
            FastPowerRoleSwap::WaitSourceOn => {
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::PsRdy)
                    .await?;

                self.protocol_layer
                    .receive_message_type(
                        &[MessageType::Control(ControlMessageType::PsRdy)],
                        TimerType::PSSourceOnSpr,
                    )
                    .await?;

                Ok(State::PrSwapToSinkStartup)
            }
        }
    }

    // PD 3.2 Sec. 8.3.3.20 Vconn Swap
    async fn execute_vconn_swap_state(&mut self, source: VcsSwapSource, state: VcsState) -> Result<State, Error> {
        match state {
            // PD 3.2 Sec. 8.3.3.20.1 (PE_VCS_Send_Swap):
            VcsState::SendSwap => {
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::VconnSwap)
                    .await?;

                let message = self
                    .protocol_layer
                    .receive_message_type(
                        &[
                            MessageType::Control(ControlMessageType::Accept),
                            MessageType::Control(ControlMessageType::Reject),
                            MessageType::Control(ControlMessageType::Wait),
                            MessageType::Control(ControlMessageType::NotSupported),
                        ],
                        TimerType::SenderResponse,
                    )
                    .await;

                match message {
                    Ok(message) => match message.header.message_type() {
                        MessageType::Control(ControlMessageType::Accept) => match self.vconn_source {
                            true => Ok(State::VconnSwap {
                                source,
                                state: VcsState::WaitForVconn,
                            }),
                            false => Ok(State::VconnSwap {
                                source,
                                state: VcsState::TurnOnVconn,
                            }),
                        },
                        MessageType::Control(ControlMessageType::Reject)
                        | MessageType::Control(ControlMessageType::Wait) => Ok(State::Ready),
                        // May also transition to ForceVconn if NotSupported message and port presently not vconn source
                        MessageType::Control(ControlMessageType::NotSupported) => Ok(State::NotSupportedReceived),
                        // `receive_message_type` filtered to the control types above.
                        _ => Err(Error::Protocol(ProtocolError::UnexpectedMessage)),
                    },
                    Err(ProtocolError::RxError(RxError::ReceiveTimeout)) => Ok(State::Ready),
                    Err(err) => Err(Error::Protocol(err)),
                }
            }
            // PD 3.2 Sec. 8.3.3.20.2 (PE_VCS_Evaluate_Swap):
            VcsState::EvaluateSwap => match self
                .protocol_layer
                .until_hard_reset(self.device_policy_manager.evaluate_vconn_swap_request())
                .await?
            {
                true => Ok(State::VconnSwap {
                    source,
                    state: VcsState::AcceptSwap,
                }),
                false => Ok(State::VconnSwap {
                    source,
                    state: VcsState::RejectSwap,
                }),
            },
            // PD 3.2 Sec. 8.3.3.20.3 (PE_VCS_Accept_Swap):
            VcsState::AcceptSwap => {
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::Accept)
                    .await?;
                match self.vconn_source {
                    true => Ok(State::VconnSwap {
                        source,
                        state: VcsState::WaitForVconn,
                    }),
                    false => Ok(State::VconnSwap {
                        source,
                        state: VcsState::TurnOnVconn,
                    }),
                }
            }
            // PD 3.2 Sec. 8.3.3.20.4 (PE_VCS_Reject_Swap):
            VcsState::RejectSwap => {
                // FIXME: Wait Message logic
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::Reject)
                    .await?;
                match source {
                    VcsSwapSource::Message => Ok(State::Ready),
                    #[cfg(feature = "epr")]
                    VcsSwapSource::Epr => Ok(State::EprMode(EprState::DiscoverCable)),
                }
            }
            // PD 3.2 Sec. 8.3.3.20.5 (PE_VCS_Wait_for_Vconn):
            VcsState::WaitForVconn => {
                self.protocol_layer
                    .receive_message_type(&[MessageType::Control(ControlMessageType::PsRdy)], TimerType::VCONNOn)
                    .await?;

                Ok(State::VconnSwap {
                    source,
                    state: VcsState::TurnOffVconn,
                })
            }
            // PD 3.2 Sec. 8.3.3.20.6 (PE_VCS_Turn_Off_Vconn):
            VcsState::TurnOffVconn => {
                self.protocol_layer
                    .until_hard_reset(self.device_policy_manager.drive_vconn(false))
                    .await?
                    .map_err(|_| Error::ReconnectionRequired)?;
                match source {
                    VcsSwapSource::Message => Ok(State::Ready),
                    #[cfg(feature = "epr")]
                    VcsSwapSource::Epr => Ok(State::EprMode(EprState::DiscoverCable)),
                }
            }
            // PD 3.2 Sec. 8.3.3.20.7 (PE_VCS_Turn_On_Vconn):
            VcsState::TurnOnVconn => {
                self.protocol_layer
                    .until_hard_reset(self.device_policy_manager.drive_vconn(true))
                    .await?
                    .map_err(|_| Error::ReconnectionRequired)?;
                Ok(State::VconnSwap {
                    source,
                    state: VcsState::SendPsRdy,
                })
            }
            // PD 3.2 Sec. 8.3.3.20.8 (PE_VCS_Send_PS_Rdy):
            VcsState::SendPsRdy => {
                self.protocol_layer
                    .transmit_control_message(ControlMessageType::PsRdy)
                    .await?;
                match source {
                    VcsSwapSource::Message => Ok(State::Ready),
                    #[cfg(feature = "epr")]
                    VcsSwapSource::Epr => Ok(State::EprMode(EprState::DiscoverCable)),
                }
            }
            // PD 3.2 Sec. 8.3.3.20.9 (PE_VCS_Force_Vconn):
            VcsState::VcsForceVconn => {
                self.protocol_layer
                    .until_hard_reset(self.device_policy_manager.drive_vconn(true))
                    .await?
                    .map_err(|_| Error::ReconnectionRequired)?;
                match source {
                    VcsSwapSource::Message => Ok(State::Ready),
                    #[cfg(feature = "epr")]
                    VcsSwapSource::Epr => Ok(State::EprMode(EprState::DiscoverCable)),
                }
            }
        }
    }

    // PD 3.2 Sec. 8.3.3.26 EPR States
    #[cfg(feature = "epr")]
    async fn execute_epr_state(&mut self, state: EprState) -> Result<State, Error> {
        epr::execute_epr_state(self, state).await
    }

    // A sink can start a new AMS while an optional query is outstanding.
    // Dispatch its request normally instead of turning it into a soft reset.
    async fn query_response(&mut self, timer: TimerType) -> Result<Option<Message>, Error> {
        match select(
            self.protocol_layer.receive_message(),
            TimerType::get_timer::<TIMER>(timer),
        )
        .await
        {
            Either::Second(()) => Ok(None),
            Either::First(Ok(message)) => match message.header.message_type() {
                MessageType::Control(
                    ControlMessageType::Reject | ControlMessageType::NotSupported | ControlMessageType::Wait,
                ) => Ok(None),
                _ => Ok(Some(message)),
            },
            Either::First(Err(ProtocolError::RxError(RxError::ReceiveTimeout | RxError::ParseError(_)))) => Ok(None),
            Either::First(Err(err)) => Err(err.into()),
        }
    }

    async fn match_message_to_state(&mut self, message: Message) -> Result<State, Error> {
        let state = match message.header.message_type() {
            MessageType::Data(DataMessageType::VendorDefined) if message.is_vdm_response() => State::Ready,
            MessageType::Data(DataMessageType::Request) => {
                if self.mode != Mode::Spr {
                    return Ok(State::HardReset);
                }

                match message.payload {
                    Some(Payload::Data(Data::Request(power_source))) => State::NegotiateCapability(power_source),
                    _ => State::SendNotSupported,
                }
            }

            #[cfg(feature = "epr")]
            MessageType::Data(DataMessageType::EprRequest) => {
                if self.mode != Mode::Epr {
                    return Ok(State::HardReset);
                }

                match message.payload {
                    Some(Payload::Data(Data::Request(power_source))) => State::NegotiateCapability(power_source),
                    _ => State::SendNotSupported,
                }
            }

            #[cfg(feature = "epr")]
            MessageType::Data(DataMessageType::EprMode) => match message.payload {
                Some(Payload::Data(Data::EprMode(epr_data))) => match epr_data.action() {
                    epr_mode::Action::Enter => match self.mode {
                        Mode::Spr => State::EprMode(EprState::Entry),
                        Mode::Epr => State::HardReset,
                    },
                    epr_mode::Action::Exit => match self.mode {
                        Mode::Spr => State::HardReset,
                        Mode::Epr => State::EprMode(EprState::ExitReceived),
                    },
                    _ => State::SendNotSupported,
                },
                _ => State::SendNotSupported,
            },

            MessageType::Control(ControlMessageType::SoftReset) => State::SoftReset,

            MessageType::Control(ControlMessageType::GetSourceCap) => match self.mode {
                Mode::Spr => State::SendCapabilities,
                #[cfg(feature = "epr")]
                Mode::Epr => State::GiveSourceCap,
            },

            MessageType::Control(ControlMessageType::VconnSwap) => State::VconnSwap {
                source: VcsSwapSource::Message,
                state: VcsState::EvaluateSwap,
            },

            MessageType::Control(ControlMessageType::DrSwap) => {
                // In EPR Mode, data role swaps are not permitted. Without the `epr` feature, the port can never be
                // in EPR mode, so the check always yields `false` and compiles out.
                #[cfg(feature = "epr")]
                let epr_violation = self.mode == Mode::Epr;
                #[cfg(not(feature = "epr"))]
                let epr_violation = false;

                if !self.dual_role {
                    State::SendNotSupported
                } else if epr_violation {
                    State::HardReset
                } else {
                    State::DrpSwap(SwapState::Data(DataRoleSwap::Evaluate))
                }
            }

            // PD 3.2 Sec. 8.3.3.19.3.1
            MessageType::Control(ControlMessageType::PrSwap) => {
                if self.dual_role {
                    State::DrpSwap(SwapState::Power(PowerRoleSwap::Evaluate))
                } else {
                    State::SendNotSupported
                }
            }

            // PD 3.2 Sec. 8.3.3.19.5.1
            MessageType::Control(ControlMessageType::FrSwap) => {
                if self.dual_role {
                    State::DrpSwap(SwapState::FastPower(FastPowerRoleSwap::Evaluate))
                } else {
                    State::SendNotSupported
                }
            }

            MessageType::Control(ControlMessageType::GetSinkCap) => {
                if self.dual_role {
                    State::DrpGiveSinkCap(Mode::Spr)
                } else {
                    State::SendNotSupported
                }
            }

            MessageType::Control(ControlMessageType::NotSupported) => State::NotSupportedReceived,

            MessageType::Extended(ExtendedMessageType::ExtendedControl) => match message.payload {
                Some(Payload::Extended(Extended::ExtendedControl(ctrl))) => match ctrl.try_message_type() {
                    // Per PD 3.2 Tab. 6.67, values not explicitly defined are Reserved.
                    // They are answered with `Not_Supported`.
                    Err(()) => State::SendNotSupported,
                    #[cfg(feature = "epr")]
                    Ok(ExtendedControlMessageType::EprGetSourceCap) => match self.mode {
                        Mode::Spr => State::GiveSourceCap,
                        Mode::Epr => State::SendCapabilities,
                    },
                    #[cfg(feature = "epr")]
                    Ok(ExtendedControlMessageType::EprGetSinkCap) => match self.dual_role {
                        true => State::DrpGiveSinkCap(Mode::Epr),
                        false => State::SendNotSupported,
                    },
                    #[cfg(feature = "epr")]
                    Ok(ExtendedControlMessageType::EprKeepAlive) => State::EprKeepAlive,
                    // Per PD 3.2 Tab. 6.67, an `EPR_KeepAlive_Ack` is only sent by a Sink.
                    // A Source receiving one answers `Not_Supported`.
                    #[cfg(feature = "epr")]
                    Ok(ExtendedControlMessageType::EprKeepAliveAck) => State::SendNotSupported,
                    #[cfg(not(feature = "epr"))]
                    Ok(_) => State::SendNotSupported,
                },
                _ => State::SendNotSupported,
            },

            _ => State::SendNotSupported,
        };

        Ok(state)
    }

    // Retain the acknowledged list to decode the next Request, even if policy has since changed.
    async fn send_capabilities(&mut self, negotiate: bool) -> Result<State, Error> {
        if negotiate && !DPM::CONTINUE_DISCOVERY {
            _ = self.caps_counter.increment();
        }
        let caps = match self.mode {
            Mode::Spr => {
                let caps = self.device_policy_manager.source_capabilities();
                #[cfg(feature = "epr")]
                if caps.has_epr_pdo_in_spr_positions() {
                    return Ok(State::HardReset);
                }
                self.protocol_layer.transmit_source_capabilities(&caps).await?;
                caps
            }
            #[cfg(feature = "epr")]
            Mode::Epr => {
                let caps = self.device_policy_manager.epr_source_capabilities();
                self.protocol_layer.transmit_epr_source_capabilities(&caps).await?;
                caps
            }
        };
        self.advertised = Some(caps);
        if !negotiate {
            return Ok(State::Ready);
        }

        // GoodCRC establishes a connection even if the following Request is rejected.
        self.connection = Connection::Connected;
        self.caps_counter.reset();
        self.hard_reset_counter.reset();
        Ok(State::NegotiateCapability(self.wait_for_sink_request().await?))
    }

    /// Wait for the sink to request a capability after the source has published all capabilities.
    /// Handles both SPR & EPR Modes.
    async fn wait_for_sink_request(&mut self) -> Result<request::PowerSource, Error> {
        // Receive a Request or EPR Request, depending on the current mode
        let message = match self.mode {
            Mode::Spr => {
                let message = self.protocol_layer.wait_for_request().await?;
                debug_assert!(message.header.message_type() == MessageType::Data(DataMessageType::Request));

                trace!("Sink Request {:?}", message);
                message
            }
            #[cfg(feature = "epr")]
            Mode::Epr => {
                let message = self.protocol_layer.wait_for_epr_request().await?;
                debug_assert!(message.header.message_type() == MessageType::Data(DataMessageType::EprRequest));

                trace!("Sink EPR Request {:?}", message);
                message
            }
        };

        // Extract the power source from the request. Handle malformed payload gracefully (protocol violation).
        // The caller's UnexpectedMessage handler (per PD 3.2 Sec. 6.6.2) transitions to Soft Reset.
        let Some(Payload::Data(Data::Request(power_source))) = message.payload else {
            return Err(Error::Protocol(ProtocolError::UnexpectedMessage));
        };

        Ok(power_source)
    }

    /// GetSourceCap
    async fn get_source_capabilities(&mut self) -> Result<SourceCapabilities, Error> {
        self.protocol_layer
            .transmit_control_message(ControlMessageType::GetSourceCap)
            .await?;

        let message = self
            .protocol_layer
            .receive_message_type(
                &[MessageType::Data(DataMessageType::SourceCapabilities)],
                TimerType::SenderResponse,
            )
            .await?;

        // Extract the power source from the request. Handle malformed payload gracefully (protocol violation).
        // The caller's UnexpectedMessage handler (per PD 3.2 Sec. 6.6.2) transitions to Soft Reset.
        let Some(Payload::Data(Data::SourceCapabilities(caps))) = message.payload else {
            return Err(Error::Protocol(ProtocolError::UnexpectedMessage));
        };

        Ok(caps)
    }

    /// GetSourceCap
    #[cfg(feature = "epr")]
    async fn get_epr_source_capabilities(&mut self) -> Result<SourceCapabilities, Error> {
        epr::get_epr_source_capabilities(&mut self.protocol_layer).await
    }
}

// Compare the raw command bits. Unrecognised commands are valid on the wire.
fn matches_discovery(request: VdmHeaderStructured, reply: VdmHeaderStructured) -> bool {
    request.standard_or_vid() == reply.standard_or_vid()
        && request.0 & 0x1f == reply.0 & 0x1f
        && reply.object_position() == 0
        && !matches!(reply.command_type(), VdmCommandType::InitiatorREQ)
}

// An RDO encodes the PDO position, not the voltage. Preserve the accepted voltage and
// current ceiling before a subsequent advertisement reuses that position. With GiveBack,
// the lower field is a minimum. Capability Mismatch can describe demand above the offer.
fn fixed_contract(caps: &SourceCapabilities, request: &PowerSource) -> Option<FixedSupply> {
    let PowerSource::FixedVariableSupply(rdo) = request else {
        return None;
    };
    let PowerDataObject::FixedSupply(pdo) = caps.pdos().get(usize::from(rdo.object_position().checked_sub(1)?))? else {
        return None;
    };
    let limit = if rdo.giveback_flag() {
        rdo.raw_operating_current()
    } else {
        // An unset maximum cannot lower the operating current of an accepted request.
        rdo.raw_max_operating_current().max(rdo.raw_operating_current())
    };
    Some(pdo.with_raw_max_current(limit.min(pdo.raw_max_current())))
}
