//! `attrids.py`（属性名・値名 → 番号の辞書リテラル）を読む。

use std::collections::HashMap;

use anyhow::{Result, anyhow};
use regex::Regex;

#[derive(Debug, Default)]
pub struct AttrIds {
    /// 辞書名（`cls_attrids` など）→ 名前 → 番号。
    pub tables: HashMap<String, HashMap<String, i64>>,
}

impl AttrIds {
    pub fn parse(src: &str) -> Result<AttrIds> {
        let head = Regex::new(r"^([A-Za-z0-9_]+)\s*=\s*\{\s*$").unwrap();
        let entry = Regex::new(r"^\s*'([^']+)'\s*:\s*(-?[0-9]+)\s*,?\s*(#.*)?$").unwrap();
        let mut tables: HashMap<String, HashMap<String, i64>> = HashMap::new();
        let mut cur: Option<String> = None;
        for line in src.lines() {
            if let Some(c) = head.captures(line) {
                cur = Some(c[1].to_string());
                tables.entry(c[1].to_string()).or_default();
                continue;
            }
            if line.trim_start().starts_with('}') {
                cur = None;
                continue;
            }
            if let (Some(t), Some(c)) = (&cur, entry.captures(line)) {
                tables.get_mut(t).unwrap().insert(c[1].to_string(), c[2].parse()?);
            }
        }
        if !tables.contains_key("cls_attrids") || !tables.contains_key("iob_attrvals") {
            return Err(anyhow!("attrids.py の形式が想定と違う"));
        }
        Ok(AttrIds { tables })
    }

    fn get(&self, table: &str, name: &str) -> Result<i64> {
        self.tables
            .get(table)
            .ok_or_else(|| anyhow!("attrids に {table} がない"))?
            .get(name)
            .copied()
            .ok_or_else(|| anyhow!("{table} に {name} がない"))
    }

    /// `<kind>_attrids[attr]`（kind は `cls`、`iob`、`gsr`、`cfg` など）。
    pub fn attr(&self, kind: &str, attr: &str) -> Result<i64> {
        self.get(&format!("{kind}_attrids"), attr)
    }

    /// `<kind>_attrvals[val]`。
    pub fn val(&self, kind: &str, val: &str) -> Result<i64> {
        self.get(&format!("{kind}_attrvals"), val)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_literals() {
        let src = "# c\ncls_attrids = {\n        'MODE':  0, # *\n        'REGMODE': 12,\n}\niob_attrvals = {\n    '1.8': 66,\n}\nx = {v: k for k, v in iob_attrvals.items()}\n";
        let ids = AttrIds::parse(src).unwrap();
        assert_eq!(ids.attr("cls", "REGMODE").unwrap(), 12);
        assert_eq!(ids.val("iob", "1.8").unwrap(), 66);
        assert!(ids.attr("cls", "NONE").is_err());
    }
}
