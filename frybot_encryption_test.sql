-- FryBot | 2026-12-01 | MySQL 8.4 local proof of concept
-- Run in a fresh MySQL session; do not use production secrets.
-- Existing tables are read only. Requires SELECT and CREATE TEMPORARY TABLES.
USE frybot_db;

SET @saved_mode = @@SESSION.block_encryption_mode;
SET SESSION block_encryption_mode = 'aes-256-cbc';
SET @demo_key = RANDOM_BYTES(32);
SET @demo_iv = RANDOM_BYTES(16);
SET @source_key = NULL;
SET @original = NULL;

-- Select one existing numeric configuration value, if present.
SELECT config_key, CAST(value AS CHAR CHARACTER SET utf8mb4)
INTO @source_key, @original
FROM system_config
WHERE value IS NOT NULL
ORDER BY config_key
LIMIT 1;

-- Explicitly label synthetic data if system_config has no non-NULL rows.
SET @data_source = IF(@original IS NULL, 'SAMPLE_ONLY', 'EXISTING_ROW');
SET @source_key = COALESCE(@source_key, 'demo_config');
SET @original = COALESCE(@original, '1.500');

DROP TEMPORARY TABLE IF EXISTS frybot_crypto_demo_20261201;
CREATE TEMPORARY TABLE frybot_crypto_demo_20261201 (
    config_key VARCHAR(50) NOT NULL,
    encrypted_value VARBINARY(255) NOT NULL,
    iv BINARY(16) NOT NULL
) ENGINE=InnoDB;

INSERT INTO frybot_crypto_demo_20261201 (config_key, encrypted_value, iv)
VALUES (@source_key, AES_ENCRYPT(@original, @demo_key, @demo_iv), @demo_iv);

-- Local verification only: do not publish real configuration values.
SELECT @data_source AS data_source, @source_key AS config_key,
       @original AS original_value;
SELECT config_key, HEX(encrypted_value) AS encrypted_hex,
       OCTET_LENGTH(encrypted_value) AS ciphertext_bytes
FROM frybot_crypto_demo_20261201;
SELECT config_key,
       CONVERT(AES_DECRYPT(encrypted_value, @demo_key, iv) USING utf8mb4) AS decrypted_value,
       CASE WHEN BINARY AES_DECRYPT(encrypted_value, @demo_key, iv) = BINARY @original
            THEN 'PASS' ELSE 'FAIL' END AS round_trip_result
FROM frybot_crypto_demo_20261201;

DROP TEMPORARY TABLE frybot_crypto_demo_20261201;
SET SESSION block_encryption_mode = @saved_mode;
SET @demo_key = NULL, @demo_iv = NULL, @original = NULL,
    @source_key = NULL, @data_source = NULL, @saved_mode = NULL;
-- CBC does not authenticate ciphertext. This script is not a production encryption design.
