import pytest
from occlusion_estimate import GapReview, Continuity


@pytest.mark.parametrize('before',['AVAILABLE','OCCUPIED'])
@pytest.mark.parametrize('after',['AVAILABLE','OCCUPIED'])
@pytest.mark.parametrize('stop',['normal','arm','offline','long','uncertain'])
def test_gap_review(before,after,stop):
    c=Continuity()
    g=GapReview()
    key='3-2'
    def tick(t,state,hidden=False,invalid=False):
        states={key:state}
        mask={key} if hidden else set()
        estimates=c.update(t,states,mask)
        report=g.update(t,states,estimates,mask,{key} if invalid else set())
        assert states=={key:state}
        return report
    tick(0,before)
    tick(1,before)
    end=15 if stop=='long' else 11
    for t in range(2,end+1):
        assert not tick(t,'UNKNOWN',True,stop=='arm' and t==end)
    if stop=='offline':
        end+=3
    for t in range(end+1,end+13):
        assert not tick(t,'UNKNOWN' if stop=='uncertain' else 'PENDING')
    report=tick(end+13,after)
    if stop=='normal':
        assert report[key]['same']==(before==after)
        assert not tick(end+20,after)
    else:
        assert not report
