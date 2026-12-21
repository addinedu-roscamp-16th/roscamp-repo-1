from localdb import *
import sys,json,csv
sys.path.insert(0,str(base/'db'))
import source_migration
run=Path.home()/'frybot_ws/runs/run_20261214_103710'
assert json.loads((run/'manifest.json').read_text())['simulation'] is True
events=list(csv.DictReader((run/'events.csv').open()))
with db(database='frybot') as c,c.cursor() as q:
 q.execute('SELECT COUNT(*) FROM visit WHERE active_table_id IS NOT NULL')
 assert q.fetchone()[0]==0
 q.execute("select operation,response,operation_result,unix_timestamp(created_at) from web_request where operation_result->>'$.session'=%s",('91746533-77e3-4fd7-a559-8faf9fed4b03',))
 matches=[]
 for op,response,result,ts in q.fetchall():
  if op not in ('order','visit'):continue
  field=op+'_id'
  web_id=int(json.loads(response)[field])
  ros_id=str(json.loads(result)['ros_'+field])
  assert any(e['event']=={'order':'ORDER','visit':'CHECKIN'}[op] and e[field]==ros_id and abs(float(e['timestamp'])-float(ts))<.2 for e in events)
  matches.append((op,web_id))
 assert set(matches)=={('visit',52),('visit',53),('order',25),('order',26)},matches
 print('Matched events:',matches)
 if '--apply' not in sys.argv:sys.exit()
 source_migration.migrate(q)
 c.begin()
 for table,where in {
  'visit':'visit_id IN (52,53)',
  'orders':'order_id IN (25,26) AND visit_id IN (52,53)',
  'order_item':'order_id IN (25,26)',
  'food_unit':'order_item_id IN (SELECT order_item_id FROM order_item WHERE order_id IN (25,26))',
  'order_request':'order_id IN (25,26) AND visit_id IN (52,53)',
  'web_request':"""operation IN ('order','visit') AND operation_result->>'$.session'='91746533-77e3-4fd7-a559-8faf9fed4b03'"""
 }.items():
  q.execute("UPDATE "+table+" SET data_source='SIM' WHERE data_source='UNKNOWN' AND "+where)
  print(table,q.rowcount)
 c.commit()
