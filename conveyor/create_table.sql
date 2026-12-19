-- Run once in the Designer: Tools > Database Query Browser,
-- datasource Sample_SQLite_Database
CREATE TABLE IF NOT EXISTS awb_scan_log (
  id         INTEGER PRIMARY KEY AUTOINCREMENT,
  t_stamp    TEXT,       -- local time 'yyyy-MM-dd HH:mm:ss'
  seq        INTEGER,    -- RecordSeq from the line
  piece_no   INTEGER,
  awb        TEXT,       -- NULL when the barcode was not read
  weight_kg  REAL,
  read_ok    INTEGER,    -- 1 = read, 0 = no-read
  xray       TEXT,       -- 'clear' / 'reject'
  outcome    TEXT        -- 'delivered' / 'rejected'
)
