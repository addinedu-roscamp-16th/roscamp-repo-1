-- FryBot | 2026-12-01 | MySQL 8.4 selective column encryption POC
-- Synthetic data only; no permanent tables/rows are modified.
-- Execute in a fresh session with SELECT and CREATE TEMPORARY TABLES privileges.
USE frybot_db;
SET NAMES utf8mb4;
SELECT VERSION() AS mysql_version, DATABASE() AS database_name;
SELECT TABLE_NAME, COLUMN_NAME, COLUMN_TYPE, IS_NULLABLE
FROM information_schema.COLUMNS
WHERE TABLE_SCHEMA = DATABASE()
  AND ((TABLE_NAME = 'event_log' AND COLUMN_NAME = 'message')
    OR (TABLE_NAME = 'incident' AND COLUMN_NAME = 'error_message'))
ORDER BY TABLE_NAME, COLUMN_NAME;
SELECT IF(COUNT(*) = 2, 'PASS', 'FAIL') AS schema_check
FROM information_schema.COLUMNS
WHERE TABLE_SCHEMA = DATABASE() AND DATA_TYPE = 'varchar'
  AND CHARACTER_MAXIMUM_LENGTH = 500
  AND ((TABLE_NAME = 'event_log' AND COLUMN_NAME = 'message')
    OR (TABLE_NAME = 'incident' AND COLUMN_NAME = 'error_message'));

SET @fb_old_mode = @@SESSION.block_encryption_mode;
SET SESSION block_encryption_mode = 'aes-256-cbc';
SELECT @@SESSION.block_encryption_mode AS encryption_mode;
SET @fb_key = RANDOM_BYTES(32);
SET @fb_log = '테스트: Pinky AMR 1번 장애 발생';
SET @fb_error = '테스트: 모터 통신 연결 실패';

CREATE TEMPORARY TABLE fb_selective_crypto_poc_20261201 (
    target_column VARCHAR(64) NOT NULL,
    test_id INT NOT NULL,
    ciphertext VARBINARY(2016) NULL,
    iv BINARY(16) NOT NULL,
    PRIMARY KEY (target_column, test_id)
);
SET @fb_iv1 = RANDOM_BYTES(16), @fb_iv2 = RANDOM_BYTES(16),
    @fb_iv3 = RANDOM_BYTES(16), @fb_iv4 = RANDOM_BYTES(16);
INSERT INTO fb_selective_crypto_poc_20261201 VALUES
 ('event_log.message', 1, AES_ENCRYPT(@fb_log, @fb_key, @fb_iv1), @fb_iv1),
 ('event_log.message', 2, AES_ENCRYPT(@fb_log, @fb_key, @fb_iv2), @fb_iv2),
 ('incident.error_message', 1, AES_ENCRYPT(@fb_error, @fb_key, @fb_iv3), @fb_iv3),
 ('incident.error_message', 2, AES_ENCRYPT(@fb_error, @fb_key, @fb_iv4), @fb_iv4);

SELECT target_column, test_id, HEX(ciphertext) AS encrypted_hex,
       HEX(iv) AS iv_hex
FROM fb_selective_crypto_poc_20261201 ORDER BY target_column, test_id;

SELECT target_column, test_id,
       CASE target_column WHEN 'event_log.message' THEN @fb_log ELSE @fb_error END AS original_message,
       CONVERT(AES_DECRYPT(ciphertext, @fb_key, iv) USING utf8mb4) AS decrypted_message,
       IF(AES_DECRYPT(ciphertext, @fb_key, iv) = CAST(CASE target_column WHEN 'event_log.message' THEN @fb_log ELSE @fb_error END AS BINARY), 'PASS', 'FAIL') AS roundtrip_result
FROM fb_selective_crypto_poc_20261201 ORDER BY target_column, test_id;

SELECT target_column, COUNT(*) AS test_count,
       SUM(CASE WHEN AES_DECRYPT(ciphertext, @fb_key, iv) = CAST(CASE target_column WHEN 'event_log.message' THEN @fb_log ELSE @fb_error END AS BINARY) THEN 1 ELSE 0 END) AS passed_count,
       IF(COUNT(*) = 2 AND COUNT(DISTINCT iv) = 2 AND COUNT(DISTINCT ciphertext) = 2, 'PASS', 'FAIL') AS random_iv_result
FROM fb_selective_crypto_poc_20261201 GROUP BY target_column ORDER BY target_column;

DROP TEMPORARY TABLE fb_selective_crypto_poc_20261201;
SET SESSION block_encryption_mode = @fb_old_mode;
SET @fb_old_mode = NULL, @fb_key = NULL, @fb_log = NULL, @fb_error = NULL,
    @fb_iv1 = NULL, @fb_iv2 = NULL, @fb_iv3 = NULL, @fb_iv4 = NULL;
-- Production: authenticated encryption (AES-GCM) at the main server,
-- managed keys outside DB/Git, migration and interface compatibility review.
