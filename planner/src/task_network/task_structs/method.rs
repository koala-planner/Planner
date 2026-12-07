
use crate::task_network::tn::HTN;

#[derive(Debug, Clone)]
pub struct Method {
    pub name: String,
    pub decomposition: HTN,
}

impl Method {
    pub fn new(name: String, decomposition: HTN) -> Method {
        Method {
            name: name,
            decomposition: decomposition,
        }
    }
}
