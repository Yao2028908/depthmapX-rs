//! Typed attribute tables, ported from mgraph440 AttributeTable / AttributeRow.
//!
//! Rows are keyed by shape reference (the same key the shape map uses), and
//! columns are created in insertion order.  Analyses insert or reset columns by
//! name, exactly as the C++ modules do, so re-running an analysis overwrites the
//! previous values rather than duplicating columns.

use std::collections::BTreeMap;

/// The value stored in a single cell.
#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    /// Single precision number (most analysis columns in depthmapX are floats).
    Float(f32),
    /// Double precision number.
    Double(f64),
    /// Integer.
    Int(i32),
    /// Text.
    Text(String),
    /// Empty cell.
    None,
}

impl Value {
    pub fn as_f64(&self) -> f64 {
        match self {
            Value::Float(v) => *v as f64,
            Value::Double(v) => *v,
            Value::Int(v) => *v as f64,
            Value::Text(s) => s.parse().unwrap_or(0.0),
            Value::None => 0.0,
        }
    }

    pub fn as_str(&self) -> String {
        match self {
            Value::Float(v) => format_float(*v as f64),
            Value::Double(v) => format_float(*v),
            Value::Int(v) => v.to_string(),
            Value::Text(s) => s.clone(),
            Value::None => String::new(),
        }
    }

    pub fn is_none(&self) -> bool {
        matches!(self, Value::None)
    }
}

/// Format a number the way depthmapX prints CSV values: up to six significant
/// decimals, trailing zeros removed.
pub fn format_float(v: f64) -> String {
    if v == v.trunc() && v.abs() < 1e15 {
        return format!("{}", v as i64);
    }
    let mut s = format!("{:.6}", v);
    while s.ends_with('0') {
        s.pop();
    }
    if s.ends_with('.') {
        s.pop();
    }
    s
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ColumnKind {
    Float,
    Double,
    Int,
    Text,
}

/// Summary statistics for a numeric column.
#[derive(Clone, Copy, Debug)]
pub struct ColumnStats {
    pub min: f64,
    pub max: f64,
    pub mean: f64,
    pub count: usize,
}

impl Default for ColumnStats {
    fn default() -> Self {
        ColumnStats { min: f64::INFINITY, max: f64::NEG_INFINITY, mean: 0.0, count: 0 }
    }
}

#[derive(Clone, Debug)]
pub struct Column {
    pub name: String,
    pub kind: ColumnKind,
    pub locked: bool,
}

/// One row of the table: its shape key and the cell values.
#[derive(Clone, Debug)]
pub struct Row {
    pub key: i32,
    pub values: Vec<Value>,
}

impl Row {
    pub fn get(&self, col: usize) -> &Value {
        self.values.get(col).unwrap_or(&Value::None)
    }

    pub fn get_f64(&self, col: usize) -> f64 {
        self.get(col).as_f64()
    }
}

/// The attribute table: columns plus rows keyed by shape reference.
#[derive(Clone, Debug, Default)]
pub struct AttributeTable {
    columns: Vec<Column>,
    rows: BTreeMap<i32, Row>,
}

impl AttributeTable {
    pub fn new() -> Self {
        AttributeTable { columns: Vec::new(), rows: BTreeMap::new() }
    }

    pub fn clear(&mut self) {
        self.columns.clear();
        self.rows.clear();
    }

    pub fn column_count(&self) -> usize {
        self.columns.len()
    }

    pub fn row_count(&self) -> usize {
        self.rows.len()
    }

    pub fn columns(&self) -> &[Column] {
        &self.columns
    }

    pub fn column_name(&self, index: usize) -> &str {
        &self.columns[index].name
    }

    pub fn rows(&self) -> impl Iterator<Item = &Row> {
        self.rows.values()
    }

    pub fn rows_mut(&mut self) -> impl Iterator<Item = &mut Row> {
        self.rows.values_mut()
    }

    pub fn keys(&self) -> Vec<i32> {
        self.rows.keys().copied().collect()
    }

    pub fn row(&self, key: i32) -> Option<&Row> {
        self.rows.get(&key)
    }

    pub fn row_mut(&mut self, key: i32) -> Option<&mut Row> {
        self.rows.get_mut(&key)
    }

    pub fn row_at(&self, index: usize) -> Option<&Row> {
        self.rows.values().nth(index)
    }

    pub fn column_index(&self, name: &str) -> Option<usize> {
        self.columns.iter().position(|c| c.name == name)
    }

    /// Insert a new float column, or reset an existing one (values cleared).
    pub fn insert_or_reset_column(&mut self, name: &str) -> usize {
        self.insert_column_internal(name, ColumnKind::Float, false)
    }

    pub fn insert_or_reset_locked_column(&mut self, name: &str) -> usize {
        self.insert_column_internal(name, ColumnKind::Float, true)
    }

    pub fn get_or_insert_locked_column(&mut self, name: &str) -> usize {
        match self.column_index(name) {
            Some(i) => i,
            None => self.insert_column_internal(name, ColumnKind::Float, true),
        }
    }

    pub fn insert_or_reset_column_kind(&mut self, name: &str, kind: ColumnKind) -> usize {
        self.insert_column_internal(name, kind, false)
    }

    fn insert_column_internal(&mut self, name: &str, kind: ColumnKind, locked: bool) -> usize {
        if let Some(i) = self.column_index(name) {
            self.columns[i].kind = kind;
            for row in self.rows.values_mut() {
                if i < row.values.len() {
                    row.values[i] = Value::None;
                }
            }
            return i;
        }
        let idx = self.columns.len();
        self.columns.push(Column { name: name.to_string(), kind, locked });
        for row in self.rows.values_mut() {
            row.values.push(Value::None);
        }
        idx
    }

    /// Add a row for the given key (idempotent).  Returns true when created.
    pub fn add_row(&mut self, key: i32) -> bool {
        if self.rows.contains_key(&key) {
            return false;
        }
        let values = vec![Value::None; self.columns.len()];
        self.rows.insert(key, Row { key, values });
        true
    }

    pub fn remove_row(&mut self, key: i32) {
        self.rows.remove(&key);
    }

    pub fn set(&mut self, key: i32, col: usize, value: Value) {
        if let Some(row) = self.rows.get_mut(&key) {
            if col < row.values.len() {
                row.values[col] = value;
            }
        }
    }

    pub fn set_float(&mut self, key: i32, col: usize, value: f32) {
        self.set(key, col, Value::Float(value));
    }

    pub fn get(&self, key: i32, col: usize) -> &Value {
        self.rows.get(&key).map(|r| r.get(col)).unwrap_or(&Value::None)
    }

    pub fn get_f64(&self, key: i32, col: usize) -> f64 {
        self.get(key, col).as_f64()
    }

    pub fn stats(&self, col: usize) -> ColumnStats {
        let mut stats = ColumnStats::default();
        let mut total = 0.0;
        for row in self.rows.values() {
            if let Some(v) = row.values.get(col) {
                if v.is_none() {
                    continue;
                }
                let f = v.as_f64();
                if f.is_nan() {
                    continue;
                }
                stats.min = stats.min.min(f);
                stats.max = stats.max.max(f);
                total += f;
                stats.count += 1;
            }
        }
        if stats.count > 0 {
            stats.mean = total / stats.count as f64;
        } else {
            stats.min = 0.0;
            stats.max = 0.0;
        }
        stats
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn columns_are_inserted_and_reset() {
        let mut t = AttributeTable::new();
        let c = t.insert_or_reset_column("Connectivity");
        assert_eq!(c, 0);
        t.add_row(0);
        t.add_row(1);
        t.set_float(0, c, 3.0);
        assert_eq!(t.get_f64(0, c), 3.0);
        let c2 = t.insert_or_reset_column("Connectivity");
        assert_eq!(c2, 0);
        assert_eq!(t.get_f64(0, c2), 0.0);
        assert_eq!(t.column_count(), 1);
    }

    #[test]
    fn stats_ignore_empty_cells() {
        let mut t = AttributeTable::new();
        let c = t.insert_or_reset_column("x");
        t.add_row(1);
        t.add_row(2);
        t.set_float(1, c, 2.0);
        t.set_float(2, c, 4.0);
        let s = t.stats(c);
        assert_eq!(s.min, 2.0);
        assert_eq!(s.max, 4.0);
        assert_eq!(s.count, 2);
        assert_eq!(s.mean, 3.0);
    }

    #[test]
    fn float_formatting_trims_zeros() {
        assert_eq!(format_float(8.0), "8");
        assert_eq!(format_float(1.5), "1.5");
        assert_eq!(format_float(-1.0), "-1");
    }
}
