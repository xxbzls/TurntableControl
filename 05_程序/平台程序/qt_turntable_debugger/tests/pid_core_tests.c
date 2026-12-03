/* Standalone regression source; deliberately not built/run by the agent. */
#include "../../转台程序20261028/H743_baseApp/Core/App/vel_ctrl/pid_core.h"
#include <assert.h>

static int near(float a,float b){return fabsf(a-b)<0.00001f;}
int main(void)
{
    TT_PIDMemory m;TT_PIDResult r;float i,e;
    TT_PIDReset(&m);i=e=0;
    assert(!TT_PIDStep(&m,&i,&e,0,1,0,.001f,1,0,0,5,5,0,0,.02f,&r));
    assert(near(i,.001f));
    assert(!TT_PIDStep(&m,&i,&e,0,1,0,.001f,3,0,r.output,5,5,0,0,.02f,&r));
    assert(near(i,.003f)); /* Trapezoidal integration, not rectangular. */

    TT_PIDReset(&m);i=.3f;e=0;
    assert(!TT_PIDStep(&m,&i,&e,1,0,0,.001f,-10,0,0,5,5,0,0,.02f,&r));
    assert(i==0&&r.output== -5); /* Disabled I cannot reappear through anti-windup. */

    TT_PIDReset(&m);i=e=0;
    assert(!TT_PIDStep(&m,&i,&e,0,0,.001f,.001f,10,10,0,5,5,0,0,.02f,&r));
    assert(r.d==0); /* Seed measurement history on first use. */
    assert(!TT_PIDStep(&m,&i,&e,0,0,.001f,.001f,100,10,0,5,5,0,0,.02f,&r));
    assert(r.d==0); /* Setpoint steps do not enter the derivative. */
    assert(!TT_PIDStep(&m,&i,&e,0,0,.001f,.001f,100,11,0,5,5,0,0,.02f,&r));
    assert(near(r.d,-.09090909f)); /* dt/(tau+dt), derivative on measurement. */

    TT_PIDReset(&m);i=e=0;
    assert(!TT_PIDStep(&m,&i,&e,1,1,0,.001f,1,0,0,5,5,0,0,.02f,&r));
    {float previous=r.output;
     assert(!TT_PIDStep(&m,&i,&e,2,1,0,.001f,1,0,previous,5,5,0,0,.02f,&r));
     assert(near(r.output,previous));}

    TT_PIDReset(&m);i=e=0;
    assert(!TT_PIDStep(&m,&i,&e,2,1,0,.001f,10,0,0,5,5,0,0,.02f,&r));
    assert(i==0&&r.output==5&&r.i_candidate>0); /* Full P+I+D saturation check. */

    TT_PIDReset(&m);i=.3f;e=0;
    assert(!TT_PIDStep(&m,&i,&e,.4f,.66f,0,.001f,0,0,0,5,5,1,-1,.02f,&r));
    assert(near(i,.3f)&&!r.recovered);
    assert(!TT_PIDStep(&m,&i,&e,.4f,.66f,0,.001f,0,0,r.output,5,5,0,-1,.02f,&r));
    assert(near(i,.29998f)&&r.recovered);
    assert(TT_PIDStep(&m,&i,&e,.4f,.66f,0,0,0,0,0,5,5,0,0,.02f,&r)== -1);
    assert(m.fault&&r.output==0);

    TT_PIDReset(&m);i=e=0;
    {unsigned k;
     for(k=0;k<50000;++k){
        const float p=(k/1000)%2?.4f:.3f;
        assert(!TT_PIDStep(&m,&i,&e,p,.66f,0,.001f,20*sinf(k*.013f),
            18*cosf(k*.007f),r.output,5,5,0,0,.02f,&r));
        assert(isfinite(r.output)&&fabsf(r.output)<=5&&fabsf(i)<=5);
     }}
    return 0;
}
