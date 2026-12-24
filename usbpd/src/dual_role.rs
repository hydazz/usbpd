//! Implementation of a dual role device

use core::marker::PhantomData;

use usbpd_traits::Driver;

use crate::sink::device_policy_manager::SinkDpm;
use crate::sink::policy_engine::{Error as SinkError, Sink};
use crate::source::device_policy_manager::SourceDpm;
use crate::source::policy_engine::{Error as SourceError, Source};
use crate::timers::Timer;
use crate::{DataRole, PowerRole, RunResult};

/// Errors that can occur in the either the sink or source policy engine state machine.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// Error while operating as a Sink
    Sink(SinkError),
    /// Error while operating as a Source
    Source(SourceError),
}

/// Dual Role Port that will automatically undergo role swaps,
/// using the defined functions in the two `DualRoleDevicePolicyManagers`
#[derive(Debug)]
pub struct DualRolePort<DRIVER, TIMER, DPM>
where
    DRIVER: Driver,
    TIMER: Timer,
    DPM: SourceDpm + SinkDpm,
{
    device_policy_manager: DPM,
    driver: DRIVER,
    timer: PhantomData<TIMER>,
}

impl<DRIVER, TIMER, DPM> DualRolePort<DRIVER, TIMER, DPM>
where
    DRIVER: Driver,
    TIMER: Timer,
    DPM: SourceDpm + SinkDpm,
{
    /// Create a new dual role policy engine with a given `driver`.
    pub fn new(driver: DRIVER, device_policy_manager: DPM) -> Self {
        Self {
            device_policy_manager,
            driver,
            timer: PhantomData,
        }
    }

    /// Run the port's state machine continuously.
    ///
    /// The loop is only broken for unrecoverable errors, for example if the port partner is unresponsive.
    ///
    /// NOTE: This function consumes the Dual Role Port Driver. A new driver must be constructed after an error is returned
    pub async fn run(mut self, initial_role: PowerRole) -> Result<(), Error> {
        let mut role = initial_role;
        // PR_Swap changes the power role only. Preserve any preceding DR_Swap.
        let mut data_role = match initial_role {
            PowerRole::Source => DataRole::Dfp,
            PowerRole::Sink => DataRole::Ufp,
        };
        let mut swapped = false;
        loop {
            (self.driver, self.device_policy_manager) = match role {
                PowerRole::Source => {
                    let mut source =
                        Source::<_, TIMER, _>::new_dual_role(self.driver, self.device_policy_manager, swapped);
                    source.protocol_layer.set_data_role(data_role);
                    let result = source.run().await.map_err(Error::Source)?;
                    debug_assert!(matches!(result, RunResult::SwapToSink));
                    data_role = source.protocol_layer.header().port_data_role();
                    role = PowerRole::Sink;
                    source.deconstruct()
                }
                PowerRole::Sink => {
                    let mut sink = Sink::<_, TIMER, _>::new_dual_role(self.driver, self.device_policy_manager);
                    sink.protocol_layer.set_data_role(data_role);
                    let result = sink.run().await.map_err(Error::Sink)?;
                    debug_assert!(matches!(result, RunResult::SwapToSource));
                    data_role = sink.protocol_layer.header().port_data_role();
                    role = PowerRole::Source;
                    sink.deconstruct()
                }
            };
            swapped = true;
        }
    }
}
