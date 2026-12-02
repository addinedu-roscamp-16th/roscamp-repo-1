#!/usr/bin/env python3
"""FryBot AES-256-GCM POC. Only synthetic data; no permanent DB writes."""
import argparse
import copy
import getpass
import json
import os
import sys

from cryptography.exceptions import InvalidTag
from cryptography.hazmat.primitives.ciphers.aead import AESGCM

SAMPLES = {
    'event_log.message': '테스트: Pinky AMR 1번 장애 발생',
    'incident.error_message': '테스트: 모터 통신 연결 실패',
    'vision_result.detail': 'TEST-PERSON-001',
}
PUBLIC = {'person_detected': True, 'distance': 0.85}
EXPECTED = {('event_log', 'message'): 'varchar(500)',
            ('incident', 'error_message'): 'varchar(500)',
            ('vision_result', 'detail'): 'json'}


def require(condition, label):
    print(f'{label}: {"PASS" if condition else "FAIL"}')
    if not condition:
        raise RuntimeError(label)


def aad_for(target, test_id):
    # Bind a ciphertext to its test target and row (not a production AAD design).
    return f'frybot-poc:v1:{target}:{test_id}'.encode('utf-8')


def make_rows(aes):
    rows = []
    for target, original in SAMPLES.items():
        for test_id in (1, 2):
            nonce = os.urandom(12)
            combined = aes.encrypt(nonce, original.encode('utf-8'), aad_for(target, test_id))
            envelope = {'algorithm': 'AES-256-GCM', 'nonce': nonce.hex(),
                        'ciphertext': combined[:-16].hex(), 'tag': combined[-16:].hex()}
            payload = ({**PUBLIC, 'person_ref': envelope}
                       if target == 'vision_result.detail' else envelope)
            rows.append((target, test_id, payload))
    return rows


def reject(aes, nonce, data, aad, label):
    try:
        aes.decrypt(nonce, data, aad)
    except InvalidTag:
        require(True, label)
    else:
        require(False, label)


def verify(rows, aes):
    expected_ids = {(target, i) for target in SAMPLES for i in (1, 2)}
    require(len(rows) == 6 and {(t, i) for t, i, _ in rows} == expected_ids, 'row_count_check')
    seen_nonces = set()
    ciphers = {target: set() for target in SAMPLES}
    for target, test_id, payload in rows:
        print(f'\n[{target} / test {test_id}]')
        envelope = payload['person_ref'] if target == 'vision_result.detail' else payload
        nonce = bytes.fromhex(envelope['nonce'])
        cipher = bytes.fromhex(envelope['ciphertext'])
        tag = bytes.fromhex(envelope['tag'])
        aad = aad_for(target, test_id)
        print('stored_json:', json.dumps(payload, ensure_ascii=False, sort_keys=True))
        require(len(nonce) == 12 and len(tag) == 16 and nonce not in seen_nonces,
                'nonce_and_tag_check')
        seen_nonces.add(nonce)
        ciphers[target].add(cipher)
        restored = aes.decrypt(nonce, cipher + tag, aad).decode('utf-8')
        print('original_message:', SAMPLES[target])
        print('decrypted_message:', restored)
        require(restored == SAMPLES[target], 'roundtrip_result')
        if target == 'vision_result.detail':
            restored_json = copy.deepcopy(payload)
            restored_json['person_ref'] = restored
            require(restored_json == {**PUBLIC, 'person_ref': SAMPLES[target]}, 'public_fields_result')
        bad_cipher = bytes([cipher[0] ^ 1]) + cipher[1:]
        bad_tag = bytes([tag[0] ^ 1]) + tag[1:]
        reject(aes, nonce, bad_cipher + tag, aad, 'ciphertext_tamper_result')
        reject(aes, nonce, cipher + bad_tag, aad, 'tag_tamper_result')
        reject(aes, nonce, cipher + tag, aad + b':wrong', 'aad_tamper_result')
        reject(AESGCM(AESGCM.generate_key(bit_length=256)), nonce, cipher + tag, aad, 'wrong_key_result')
    for target, values in ciphers.items():
        require(len(values) == 2, f'{target} random_nonce_result')
    print('\nSUMMARY: 6/6 roundtrip PASS; tamper/wrong-key rejection PASS')


def mysql_roundtrip(args, rows):
    import mysql.connector
    conn = mysql.connector.connect(host=args.host, port=args.port, user=args.user,
                                   password=getpass.getpass('MySQL password: '),
                                   database='frybot_db', connection_timeout=5,
                                   charset='utf8mb4')
    try:
        cur = conn.cursor()
        try:
            cur.execute('SELECT VERSION(), DATABASE()')
            print('mysql_version, database_name:', cur.fetchone())
            cur.execute("""SELECT TABLE_NAME, COLUMN_NAME, COLUMN_TYPE
                FROM information_schema.COLUMNS WHERE TABLE_SCHEMA = DATABASE()
                AND ((TABLE_NAME='event_log' AND COLUMN_NAME='message')
                OR (TABLE_NAME='incident' AND COLUMN_NAME='error_message')
                OR (TABLE_NAME='vision_result' AND COLUMN_NAME='detail'))""")
            actual = {(t, c): typ.lower() for t, c, typ in cur.fetchall()}
            print('schema:', actual)
            require(actual == EXPECTED, 'schema_check')
            cur.execute('''CREATE TEMPORARY TABLE frybot_gcm_poc_temp (
                target_column VARCHAR(64) NOT NULL,
                test_id INT NOT NULL,
                payload JSON NOT NULL,
                PRIMARY KEY (target_column, test_id)) ENGINE=InnoDB''')
            try:
                cur.executemany('INSERT INTO frybot_gcm_poc_temp VALUES (%s,%s,%s)',
                                [(t, i, json.dumps(p, ensure_ascii=False)) for t, i, p in rows])
                cur.execute('SELECT target_column, test_id, payload FROM frybot_gcm_poc_temp ORDER BY target_column, test_id')
                result = [(t, i, json.loads(p)) for t, i, p in cur.fetchall()]
                require(len(result) == len(rows), 'mysql_storage_check')
                return result
            finally:
                cur.execute('DROP TEMPORARY TABLE frybot_gcm_poc_temp')
        finally:
            cur.close()
    finally:
        conn.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=3306)
    parser.add_argument('--user', default='root')
    parser.add_argument('--local-only', action='store_true', help='Crypto-only test, no DB connection')
    args = parser.parse_args()
    aes = AESGCM(AESGCM.generate_key(bit_length=256))
    print('algorithm: AES-256-GCM; ephemeral 256-bit test key (not printed)')
    rows = make_rows(aes)
    if args.local_only:
        print('mode: Python only (MySQL NOT tested)')
    else:
        print('mode: MySQL temporary-table storage roundtrip')
        rows = mysql_roundtrip(args, rows)
    verify(rows, aes)
    print('DB integration:', 'NOT TESTED' if args.local_only else 'PASS')


if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        print(f'FAIL: {exc}', file=sys.stderr)
        sys.exit(1)
