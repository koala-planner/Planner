#![allow(dead_code)]
use indexmap::IndexSet;

/// A fact's id is its insertion index in `literals`.
#[derive(Debug, Clone)]
pub struct Facts {
    literals: IndexSet<String>,
}

impl Facts {
    pub fn new(literals: Vec<String>) -> Facts {
        Facts {
            literals: literals.into_iter().collect(),
        }
    }

    pub fn get_id(&self, fact: &str) -> u32 {
        self.literals
            .get_index_of(fact)
            .unwrap_or_else(|| panic!("unknown fact: {fact}")) as u32
    }

    pub fn get_fact(&self, id: u32) -> &String {
        &self.literals[id as usize]
    }

    pub fn extend(&mut self, extension: Vec<String>) {
        self.literals.extend(extension);
    }

    pub fn count(&self) -> u32 {
        self.literals.len() as u32
    }

    pub fn contains(&self, literal: &String) -> bool {
        self.literals.contains(literal)
    }

    pub fn get_all_ids(&self) -> Vec<u32> {
        (0..self.count()).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    pub fn correctness_test() {
        let literals = Vec::from([
            String::from("+at[waypoint0, rover0]"),
            String::from("-at[waypoint0, rover0]"),
            String::from("+at[waypoint1, rover0]"),
            String::from("-at[waypoint1, rover0]"),
        ]);
        let facts = Facts::new(literals);
        assert_eq!(facts.get_id("+at[waypoint0, rover0]"), 0);
        assert_eq!(facts.get_id("-at[waypoint0, rover0]"), 1);
        assert_eq!(facts.get_id("+at[waypoint1, rover0]"), 2);
        assert_eq!(facts.get_id("-at[waypoint1, rover0]"), 3);

        assert_eq!(facts.get_fact(0), "+at[waypoint0, rover0]");
        assert_eq!(facts.get_fact(1), "-at[waypoint0, rover0]");
        assert_eq!(facts.get_fact(2), "+at[waypoint1, rover0]");
        assert_eq!(facts.get_fact(3), "-at[waypoint1, rover0]");
    }

    #[test]
    pub fn extension_test() {
        let literals = Vec::from([
            String::from("+at[waypoint0, rover0]"),
            String::from("-at[waypoint0, rover0]"),
            String::from("+at[waypoint1, rover0]"),
            String::from("-at[waypoint1, rover0]"),
        ]);
        let mut facts = Facts::new(literals);
        let extension = Vec::from([String::from("Reached_t1"), String::from("Reached_t2")]);
        facts.extend(extension);
        assert_eq!(facts.get_id("+at[waypoint0, rover0]"), 0);
        assert_eq!(facts.get_id("-at[waypoint0, rover0]"), 1);
        assert_eq!(facts.get_id("+at[waypoint1, rover0]"), 2);
        assert_eq!(facts.get_id("-at[waypoint1, rover0]"), 3);
        assert_eq!(facts.get_id("Reached_t1"), 4);
        assert_eq!(facts.get_id("Reached_t2"), 5);

        assert_eq!(facts.get_fact(0), "+at[waypoint0, rover0]");
        assert_eq!(facts.get_fact(1), "-at[waypoint0, rover0]");
        assert_eq!(facts.get_fact(2), "+at[waypoint1, rover0]");
        assert_eq!(facts.get_fact(3), "-at[waypoint1, rover0]");
        assert_eq!(facts.get_fact(4), "Reached_t1");
        assert_eq!(facts.get_fact(5), "Reached_t2");
    }

    #[test]
    pub fn extend_from_empty_test() {
        let mut facts = Facts::new(vec![]);
        facts.extend(vec![String::from("a"), String::from("b")]);
        assert_eq!(facts.count(), 2);
        assert_eq!(facts.get_id("a"), 0);
        assert_eq!(facts.get_id("b"), 1);
        assert_eq!(facts.get_fact(0), "a");
        assert_eq!(facts.get_fact(1), "b");
        assert_eq!(facts.get_all_ids(), vec![0, 1]);
    }
}
