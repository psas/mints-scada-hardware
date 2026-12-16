use core::cmp::Ordering;

use heapless::Vec;

#[derive(PartialEq, PartialOrd, Eq, Ord)]
pub enum CanCmdKind {
    // The priority of a message is determined by its discriminant
    // higher on this list == a lower discriminant == a higher priority
    WriteReg,
    ReadReg,
}

pub struct CanCmd {
    pub kind: CanCmdKind,
    pub buf: Vec<u8, 8>,
}

impl CanCmd {
    pub fn new(kind: CanCmdKind, buf: Vec<u8, 8>) -> Self {
        Self { kind, buf }
    }
}

// We want Ord for the PriorityChannel so that some messages can be handled at a higher priority
// but we only want it to compare the kind of command for ordering, not the data
impl Ord for CanCmd {
    fn cmp(&self, other: &Self) -> Ordering {
        self.kind.cmp(&other.kind)
    }
}

impl PartialOrd for CanCmd {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl PartialEq for CanCmd {
    fn eq(&self, other: &Self) -> bool {
        self.kind == other.kind
    }
}

impl Eq for CanCmd {}

#[cfg(test)]
mod test {
    use super::*;
    use heapless::Vec;

    #[test]
    fn test_can_cmd_impl_ord() {
        let cmd_higher = CanCmd::new(CanCmdKind::WriteReg, Vec::from([0; 8]));
        let cmd_lower = CanCmd::new(CanCmdKind::ReadReg, Vec::from([0; 8]));
        assert!(cmd_higher < cmd_lower)
    }
}
