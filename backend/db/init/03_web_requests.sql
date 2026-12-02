-- Apply once to an existing FryBot database before enabling the web write routes.
USE frybot;

CREATE TABLE IF NOT EXISTS web_request (
  operation VARCHAR(24) CHARACTER SET ascii COLLATE ascii_bin NOT NULL,
  request_key VARCHAR(128) COLLATE utf8mb4_bin NOT NULL,
  request_hash BINARY(32) NOT NULL,
  response JSON NULL,
  operation_id CHAR(36) CHARACTER SET ascii COLLATE ascii_bin NULL,
  operation_result JSON NULL,
  created_at DATETIME(3) NOT NULL DEFAULT CURRENT_TIMESTAMP(3),
  PRIMARY KEY (operation, request_key),
  UNIQUE KEY (operation_id)
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4;
