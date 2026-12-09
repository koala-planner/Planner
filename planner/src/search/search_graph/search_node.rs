#![allow(dead_code)]
use std::{collections::HashSet, rc::Rc};

use super::*;
use super::HTN;

#[derive(Debug)]
pub struct SearchGraphNode {
    pub parents: Option<Vec<u32>>,
    pub tn: Rc<HTN>,
    pub state: Rc<HashSet<u32>>,
    pub connections: Option<NodeConnections>,
    pub cost: f32,
    pub status: NodeStatus,
    pub depth: u16,
    pub success_probability: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub enum NodeStatus {
    Solved,
    OnGoing,
    Failed,
}

impl NodeStatus {
    pub fn is_terminal(&self) -> bool {
        match self {
            Self::Failed => true,
            Self::Solved => true,
            Self::OnGoing => false,
        }
    }
}

impl SearchGraphNode {
    pub fn mark(&mut self, i: u32) {
        self.clear_marks();
        self.connections.as_mut().unwrap().mark(i)
    }
    pub fn get_marked_connection(&self) -> Option<&Connector> {
        for item in self.connections.as_ref().unwrap().children.iter() {
            if item.is_marked {
                return Some(item);
            }
        }
        None
    }
    pub fn clear_marks(&mut self) {
        self.connections.as_mut().unwrap().clear_marks()
    }

    pub fn has_children(&self) -> bool {
        match self.connections {
            Some(_) => true,
            None => false,
        }
    }

    pub fn add_parent(&mut self, _id: u32) {
        // no-op: parent lists for cycle detection are set at node creation
    }

    pub fn is_terminal(&self) -> bool {
        self.status.is_terminal()
    }

    pub fn is_goal(&self) -> bool {
        self.tn.is_empty()
    }
}
