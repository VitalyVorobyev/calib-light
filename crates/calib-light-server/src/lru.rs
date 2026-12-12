//! Small weight-bounded least-recently-used map for server-side caches.
//!
//! Capacities are small (tens to hundreds of entries), so eviction scans for the oldest entry
//! (`O(n)`) instead of maintaining an intrusive list. Callers wrap the map in a mutex held only
//! for lookups and inserts, never while the cached value is computed.

use std::collections::HashMap;
use std::hash::Hash;

struct Entry<V> {
    value: V,
    weight: usize,
    last_used: u64,
}

/// Map whose total entry weight stays within `budget`; inserting evicts the least recently used
/// entries first.
pub(crate) struct WeightedLru<K, V> {
    budget: usize,
    total: usize,
    clock: u64,
    entries: HashMap<K, Entry<V>>,
}

impl<K: Eq + Hash + Clone, V: Clone> WeightedLru<K, V> {
    /// Empty map holding entries of total weight at most `budget`.
    pub(crate) fn new(budget: usize) -> Self {
        Self {
            budget,
            total: 0,
            clock: 0,
            entries: HashMap::new(),
        }
    }

    /// Clone of the value under `key`, marking it most recently used.
    pub(crate) fn get(&mut self, key: &K) -> Option<V> {
        self.clock += 1;
        let entry = self.entries.get_mut(key)?;
        entry.last_used = self.clock;
        Some(entry.value.clone())
    }

    /// Insert (or replace) `value` of `weight` under `key`, evicting least recently used entries
    /// until it fits. A value heavier than the whole budget is not stored.
    pub(crate) fn insert(&mut self, key: K, value: V, weight: usize) {
        self.remove(&key);
        if weight > self.budget {
            return;
        }
        while self.total + weight > self.budget {
            let Some(oldest) = self
                .entries
                .iter()
                .min_by_key(|(_, e)| e.last_used)
                .map(|(k, _)| k.clone())
            else {
                break;
            };
            self.remove(&oldest);
        }
        self.clock += 1;
        self.total += weight;
        self.entries.insert(
            key,
            Entry {
                value,
                weight,
                last_used: self.clock,
            },
        );
    }

    fn remove(&mut self, key: &K) {
        if let Some(old) = self.entries.remove(key) {
            self.total -= old.weight;
        }
    }

    /// Number of cached entries.
    #[cfg(test)]
    pub(crate) fn len(&self) -> usize {
        self.entries.len()
    }
}

#[cfg(test)]
mod tests {
    use super::WeightedLru;

    #[test]
    fn evicts_least_recently_used_until_the_budget_fits() {
        let mut lru = WeightedLru::new(10);
        lru.insert("a", 1, 4);
        lru.insert("b", 2, 4);
        assert_eq!(lru.get(&"a"), Some(1));
        lru.insert("c", 3, 4);
        assert_eq!(lru.get(&"b"), None, "b was least recently used");
        assert_eq!(lru.get(&"a"), Some(1));
        assert_eq!(lru.get(&"c"), Some(3));
        lru.insert("huge", 4, 11);
        assert_eq!(lru.get(&"huge"), None, "heavier than the budget");
        assert_eq!(lru.len(), 2);
        lru.insert("a", 5, 10);
        assert_eq!((lru.get(&"a"), lru.len()), (Some(5), 1));
    }
}
