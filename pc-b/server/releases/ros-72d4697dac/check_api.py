import os,json,sys,urllib.request

def blockers(state):
    rest, fleet = state['rest'], state['fms']
    if not rest['tables'] or fleet['all_stopped']:
        yield 'tables unavailable or fleet stopped'
    for key, rows, finished in [
        ('tables',rest['tables'],{'AVAILABLE'}),
        ('visits',rest['visits'],{'LEFT','REJECTED','CANCELED'}),
        ('orders',rest['orders'],{'COMPLETED','CANCELED'}),
        ('tasks',fleet['tasks'],{'DONE','CANCELED'}),
    ]:
        for row in rows:
            if row['state'] not in finished:
                yield f"{key} {row['id']} {row['state']}"
    for robot in fleet['robots']:
        parked = (robot['at_home'] and robot['state'] in ('IDLE','CHARGING'))
        standby = (robot['state']=='STANDBY' and robot['available']
                   and not robot['off_node'] and not robot['blocked_by'])
        if (not (parked or standby) or not robot['online'] or robot['error']
                or robot['paused'] or robot['task'] or robot['carrying']
                or robot['route'] or robot['heading'] or robot['remaining'] != 0):
            yield f"robot {robot['id']} {robot['state']} home={robot['at_home']}"

if __name__=='__main__':
    url=os.environ['FRYBOT_ROS_WEB_URL'].rstrip('/')
    state=json.load(urllib.request.urlopen(url+'/api/state',timeout=4))
    if not state['world'] or len(state['fms']['robots'])<3:
        sys.exit('SIM unavailable')
    if sys.argv[1]=='idle':
        busy=list(blockers(state))
        if busy:
            sys.exit('Deployment deferred: '+', '.join(busy))
    print('API -> ROS SIM OK',state['rest']['run_id'])
