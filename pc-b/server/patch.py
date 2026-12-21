from localdb import *
p=base/'api/main.py'
s=p.read_text()
i=s.index('@contextmanager')
s=s[:i]+'''GUIDE = os.getenv('FRYBOT_SCHEMA') == 'guide'
QTY_COLUMN = 'quantity' if GUIDE else 'qty'
TABLE_STATES = {'ASSIGNED': 'RESERVED', 'IN_USE': 'OCCUPIED'} if GUIDE else {}
API_STATES = {v: k for k, v in TABLE_STATES.items()}


def guide_item(cur, order_id, menu_id, price, qty):
    if qty < 1 or qty > 1000 or price * qty >= 10**10:
        raise HTTPException(422, 'invalid order quantity or subtotal')
    cur.execute('INSERT INTO order_item (order_id,menu_id,quantity,unit_price,subtotal) '
                'VALUES (%s,%s,%s,%s,%s)', (order_id, menu_id, qty, price, price * qty))
    item_id = cur.lastrowid
    cur.executemany("INSERT INTO food_unit (order_item_id,unit_no,status) VALUES (%s,%s,'ORDERED')",
                    [(item_id, n) for n in range(1, qty + 1)])


'''+s[i:]
s=s.replace("cur.execute('SELECT m.name, oi.qty FROM","cur.execute(f'SELECT m.name, oi.{QTY_COLUMN} AS qty FROM").replace("'i.order_item_id, i.menu_id, i.qty,", "f'i.order_item_id, i.menu_id, i.{QTY_COLUMN} AS qty,")
s=s.replace("row['table_code']",'''row.get('table_code', f"T{row['table_id']}")''').replace("'status': row['table_status']", "'status': API_STATES.get(row['table_status'], row['table_status'])")
s=s.replace("status = ROS_TABLE.get(t['state'], 'CLEANING')","status = ROS_TABLE.get(t['state'], 'CLEANING')\n            status = TABLE_STATES.get(status, status)")
s=s.replace("(seated_status, table_id))","(TABLE_STATES.get(seated_status, seated_status), table_id))")
s=s.replace('''"UPDATE dining_table SET status='ASSIGNED' "
                'WHERE table_id=%s', (table_id,))''',"""'UPDATE dining_table SET status=%s WHERE table_id=%s',
                (TABLE_STATES.get('ASSIGNED', 'ASSIGNED'), table_id))""")
s=s.replace("cur.execute('SELECT menu_id, name, is_available FROM menu ORDER BY menu_id')","price = 'price' if GUIDE else 'NULL'\n        cur.execute(f'SELECT menu_id, name, is_available, {price} AS price FROM menu ORDER BY menu_id')").replace("'price': None, 'image_url':","'image_url':")
s=s.replace("cur.execute(f'SELECT menu_id, name FROM menu WHERE is_available", "price = 'price' if GUIDE else 'NULL'\n        cur.execute(f'SELECT menu_id, name, {price} AS price FROM menu WHERE is_available")
i=s.index("        cur.executemany('INSERT INTO order_item")
j=s.index('        if link is not None:',i)
s=s[:i]+'''        if GUIDE:
            prices = {row['menu_id']: row['price'] for row in menu_rows}
            for item in request.items:
                guide_item(cur, order_id, item.menu_id, prices[item.menu_id], item.qty)
        else:
'''+''.join('    '+l for l in s[i:j].splitlines(True))+s[j:]
s=s.replace("        for name in names:\n",'''        for name in names:
            if GUIDE:
                cur.execute('SELECT menu_id,price FROM menu WHERE name=%s AND is_available FOR SHARE', (name,))
                menus = cur.fetchall()
                if len(menus) != 1:
                    raise HTTPException(409, 'menu unavailable or ambiguous')
                guide_item(cur, order_id, menus[0]['menu_id'], menus[0]['price'],
                           1 if cmd.qty is None else cmd.qty)
                continue
''')
p.write_text(s)
