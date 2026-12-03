-- FryBot: vision_result.detail selective JSON encryption POC
-- MySQL 8.4 / AES-256-CBC. Synthetic data only.
-- No permanent table or data changes. Run in a dedicated MySQL session.
USE frybot_db;

SELECT VERSION() AS mysql_version, DATABASE() AS database_name;
SELECT TABLE_NAME, COLUMN_NAME, DATA_TYPE
FROM information_schema.COLUMNS
WHERE TABLE_SCHEMA = DATABASE()
  AND TABLE_NAME = 'vision_result' AND COLUMN_NAME = 'detail';
SELECT IF(COUNT(*) = 1, 'PASS', 'FAIL') AS schema_check
FROM information_schema.COLUMNS
WHERE TABLE_SCHEMA = DATABASE()
  AND TABLE_NAME = 'vision_result' AND COLUMN_NAME = 'detail'
  AND DATA_TYPE = 'json';

SET @fb_v_old_mode = @@SESSION.block_encryption_mode;
SET SESSION block_encryption_mode = 'aes-256-cbc';
SELECT @@SESSION.block_encryption_mode AS encryption_mode;
SET @fb_v_key = RANDOM_BYTES(32);
SET @fb_v_iv1 = RANDOM_BYTES(16);
SET @fb_v_iv2 = RANDOM_BYTES(16);
SET @fb_v_original = '{"person_detected":true,"distance":0.85,"person_ref":"TEST-PERSON-001"}';
SET @fb_v_secret = JSON_UNQUOTE(JSON_EXTRACT(@fb_v_original, '$.person_ref'));

DROP TEMPORARY TABLE IF EXISTS frybot_vision_crypto_poc;
CREATE TEMPORARY TABLE frybot_vision_crypto_poc (
    test_id INT PRIMARY KEY,
    encrypted_detail JSON NOT NULL
);

INSERT INTO frybot_vision_crypto_poc (test_id, encrypted_detail)
VALUES
(1, JSON_SET(@fb_v_original, '$.person_ref', JSON_OBJECT(
    'ciphertext', HEX(AES_ENCRYPT(@fb_v_secret, @fb_v_key, @fb_v_iv1)),
    'iv', HEX(@fb_v_iv1)))),
(2, JSON_SET(@fb_v_original, '$.person_ref', JSON_OBJECT(
    'ciphertext', HEX(AES_ENCRYPT(@fb_v_secret, @fb_v_key, @fb_v_iv2)),
    'iv', HEX(@fb_v_iv2))));

SELECT test_id, JSON_PRETTY(encrypted_detail) AS encrypted_detail
FROM frybot_vision_crypto_poc ORDER BY test_id;

SELECT test_id, @fb_v_secret AS original_person_ref,
       decrypted_person_ref,
       IF(CAST(decrypted_person_ref AS BINARY) = CAST(@fb_v_secret AS BINARY),
          'PASS', 'FAIL') AS roundtrip_result,
       IF(JSON_EXTRACT(encrypted_detail, '$.person_detected') = JSON_EXTRACT(@fb_v_original, '$.person_detected')
          AND JSON_EXTRACT(encrypted_detail, '$.distance') = JSON_EXTRACT(@fb_v_original, '$.distance'),
          'PASS', 'FAIL') AS public_fields_result
FROM (
    SELECT test_id, encrypted_detail,
           CONVERT(AES_DECRYPT(
               UNHEX(JSON_UNQUOTE(JSON_EXTRACT(encrypted_detail, '$.person_ref.ciphertext'))),
               @fb_v_key,
               UNHEX(JSON_UNQUOTE(JSON_EXTRACT(encrypted_detail, '$.person_ref.iv')))
           ) USING utf8mb4) AS decrypted_person_ref
    FROM frybot_vision_crypto_poc
) AS decoded ORDER BY test_id;

SELECT COUNT(*) AS test_count,
       IF(COUNT(*) = 2
          AND COUNT(DISTINCT JSON_UNQUOTE(JSON_EXTRACT(encrypted_detail, '$.person_ref.iv'))) = 2
          AND COUNT(DISTINCT JSON_UNQUOTE(JSON_EXTRACT(encrypted_detail, '$.person_ref.ciphertext'))) = 2,
          'PASS', 'FAIL') AS random_iv_result
FROM frybot_vision_crypto_poc;

DROP TEMPORARY TABLE frybot_vision_crypto_poc;
SET SESSION block_encryption_mode = @fb_v_old_mode;
SET @fb_v_key = NULL, @fb_v_iv1 = NULL, @fb_v_iv2 = NULL,
    @fb_v_original = NULL, @fb_v_secret = NULL, @fb_v_old_mode = NULL;
