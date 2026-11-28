"""Critical A1 synthetic falsification gate; run as a module from repo root."""
import json
import numpy as np
from .protocol import button, branch_linear, branch_force, ref_force, ref_potential, load_profile, Relay, RefMemory
from .metrics import evaluate

def main():
    b=button('A');checks={}
    def check(name,value):
        checks[name]=bool(value)
        assert value,name
    kH,sH=branch_linear(b,0);kL,sL=branch_linear(b,1)
    check('A kH 1109.3 N/m',abs(kH-1109.3)<.1)
    check('A qH -0.2353 mm',abs(sH*1000+.2353)<.0001)
    check('A kL 305.6 N/m',abs(kL-305.6)<.1)
    check('A qL -0.6303 mm',abs(sL*1000+.6303)<.0001)
    check('Dpad inertia includes parallel axis',button('Dpad_up').inertia>button('Dpad_up').inertia_com[0][0])
    r=Relay(b);check('relay press inclusive',r.update(b.q_p)==1);check('relay memory',r.update(b.q_m)==1);check('relay release inclusive',r.update(b.q_r)==0)
    m=RefMemory(b);check('ref memory press',m.update(b.q_v)=='unload');check('ref memory release',m.update(b.q_a)=='load')
    for state in ('load','unload'):
        q=np.linspace(.001*b.T,.999*b.T,1000);eps=b.T*1e-7
        error=np.max(np.abs((ref_potential(b,state,q+eps)-ref_potential(b,state,q-eps))/(2*eps)-ref_force(b,state,q)))
        check('analytic potential derivative '+state,error<1e-6*b.Fp)
    dt=.001
    def trace(case):
        p=load_profile(case,b,dt);n=p.n_steps
        return dict(t=p.t,P_cmd=p.P,P_meas=p.P.copy(),q=np.zeros(n),v=np.zeros(n),z=np.zeros(n,dtype=int))
    tr=trace('C1_ramp');t=tr['t'];q=np.where(t<3,t/3,(6-t)/3)*b.T;q[t>=6]=0
    z=((t>=1.35)&(t<5.1)).astype(int)
    tr.update(q=q,z=z,P_meas=branch_force(b,z,q),v=np.zeros(len(q)))
    ideal=evaluate(tr,b,'C1_ramp',dt)
    check('K1 ideal quasi-static passes',ideal['K1']['pass'])
    tiny={k:v[::1000] for k,v in tr.items()}
    check('K1 fewer than 20 fails',not evaluate(tiny,b,'C1_ramp',dt)['K1']['pass'])
    check('K3 wrong force release fails',not ideal['K3']['pass'])
    tr=trace('C2b_hold_1.1_from_released');tr['q'][:]=.55*b.T
    check('K2 snap-region rest fails',not evaluate(tr,b,'C2b_hold_1.1_from_released',dt)['K2']['pass'])
    tr=trace('C3p@5');tr['z']=np.arange(len(tr['q']))%2;tr['q']=np.where(tr['z'],.8,.2)*b.T
    check('K4 chatter fails',not evaluate(tr,b,'C3p@5',dt)['K4']['pass'])
    tr=trace('C4_tap');tr['q'][100]=1.02*b.T
    check('K5 overtravel fails',not evaluate(tr,b,'C4_tap',dt)['K5']['pass'])
    tr=trace('C4_tap');tr['q'][100:107]=np.array([1,.96,1,.96,1,.96,1])*b.T
    scored=evaluate(tr,b,'C4_tap',dt)
    check('K5 repeated bounce fails',not scored['K5']['pass'] and scored['K5']['max_rebounds']==3)
    tr=trace('C2a_hold_0.9_from_released');t=tr['t'];tr['q']=(.2+.001*np.exp(.3*t)*np.sin(2*np.pi*5*t))*b.T
    scored=evaluate(tr,b,'C2a_hold_0.9_from_released',dt)
    check('K6 growing oscillation fails',not scored['K6']['pass'] and not scored['K6']['growth']['pass'])
    tr=trace('C4_tap');tr['v'][10:]=10
    scored=evaluate(tr,b,'C4_tap',dt)
    check('K6 energy creation fails',not scored['K6']['pass'] and scored['K6']['max_energy_residual']>.02*b.Fp*b.T)
    print(json.dumps({'checks':checks,'pass':all(checks.values()),'A':dict(k_H=kH,q_H_star=sH,k_L=kL,q_L_star=sL),'Dpad_inertia':button('Dpad_up').inertia},indent=2))

if __name__=='__main__':main()
