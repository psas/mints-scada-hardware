use defmt::info;
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex,
    priority_channel::{Min, PriorityChannel},
};
use mints_lib::cmd::{CanCmd, CanCmdKind};

pub static CAN_CMD_DISPATCH_CHANNEL: PriorityChannel<CriticalSectionRawMutex, CanCmd, Min, 8> =
    PriorityChannel::new();

#[embassy_executor::task]
pub async fn handle_cmds() {
    loop {
        let incoming_cmd = CAN_CMD_DISPATCH_CHANNEL.receive().await;

        match incoming_cmd.kind {
            CanCmdKind::WriteReg => {
                info!("Received write cmd");
            }
            CanCmdKind::ReadReg => {
                info!("Received read cmd");
            }
        }
    }
}
