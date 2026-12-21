"""MySQL 8.4 migration for the final FryBot schema. Run with an admin cursor."""
HISTORY = ('visit','orders','order_request','order_item','food_unit','web_request',
           'event_log','incident','vision_result','task','task_dispatch','task_execution','task_receipt')
PARENTS = {
    'orders': ('visit','visit_id'), 'order_request': ('orders','order_id'),
    'order_item': ('orders','order_id'), 'food_unit': ('order_item','order_item_id'),
    'task_dispatch': ('task','task_id'), 'task_execution': ('task','task_id'),
    'task_receipt': ('task','task_id'),
}


def migrate(q):
    q.execute('SELECT MAX(version) FROM schema_version')
    version = q.fetchone()[0]
    if version == 4:
        return
    if version != 2:
        raise RuntimeError('Expected final schema v2')
    for table in (*HISTORY, 'dining_table'):
        q.execute(f"SHOW COLUMNS FROM {table} LIKE 'data_source'")
        if not q.fetchone():
            q.execute(f"""ALTER TABLE {table} ADD COLUMN data_source
                ENUM('UNKNOWN','REAL','SIM') NOT NULL DEFAULT 'UNKNOWN'
                COMMENT 'UNKNOWN = unverified historical origin'""")
    for table in HISTORY:
        guard = ''
        if table in PARENTS:
            parent, key = PARENTS[table]
            guard = f"""
                IF NEW.{key} IS NOT NULL AND NOT EXISTS (
                  SELECT 1 FROM {parent} WHERE {key}=NEW.{key} AND data_source=NEW.data_source
                ) THEN SIGNAL SQLSTATE '45000' SET MESSAGE_TEXT='FryBot parent source mismatch'; END IF;
            """
        q.execute(f"""CREATE TRIGGER IF NOT EXISTS tag_{table}_source BEFORE INSERT ON {table}
          FOR EACH ROW BEGIN
            IF NEW.data_source='UNKNOWN' AND @frybot_source IN ('REAL','SIM') THEN
              SET NEW.data_source=@frybot_source;
            END IF;
            IF NEW.data_source NOT IN ('REAL','SIM') OR
              (@frybot_source IS NOT NULL AND NEW.data_source<>@frybot_source) THEN
              SIGNAL SQLSTATE '45000' SET MESSAGE_TEXT='FryBot REAL or SIM source required';
            END IF;
            {guard}
          END""")
    q.execute("""CREATE TABLE IF NOT EXISTS robot_latest (
        data_source ENUM('REAL','SIM') NOT NULL,
        robot_id VARCHAR(20) NOT NULL,
        run_id VARCHAR(128) NOT NULL,
        observed_at_utc DATETIME(3) NOT NULL,
        state VARCHAR(64) NOT NULL,
        battery_pct DOUBLE NULL,
        is_charging BOOLEAN NULL,
        PRIMARY KEY (data_source, robot_id),
        CHECK (data_source IN ('REAL','SIM')),
        CHECK (battery_pct BETWEEN 0 AND 100)
    ) ENGINE=InnoDB COMMENT='Latest online ROS state per source, observation time in UTC'""")
    q.execute("""INSERT INTO schema_version VALUES
        (4, 'Final schema: REAL/SIM provenance and per-source robot_latest', NOW())""")
