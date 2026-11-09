"""Interpret the actual C I-update expressions; no C/Keil/Qt compilation.

This checks arithmetic and recorded input exposure, not motor stability or
counterfactual overshoot. Full ISR/ownership regressions are in the C++ tests.
"""
from pathlib import Path
import ctypes
import csv
import json
import math
import random
import re
import sys
import unittest
from pycparser import c_ast, c_parser

ROOT = Path(__file__).resolve().parents[3]
APP = ROOT / '转台程序20261028/H743_baseApp/Core/App'
FOLDER = Path(__file__).resolve().parents[1] / 'live_pid_legacy_COM4_20261108_100724'
f32 = lambda value: ctypes.c_float(value).value


class CExpressions:
    """Small expression interpreter, deliberately fails on unsupported syntax."""
    def __init__(self):
        helper = (APP/'vel_ctrl/vel_integral.h').read_text(encoding='utf-8')
        helper = re.sub(r'/\*.*?\*/', '', helper, flags=re.S)
        helper = '\n'.join(line for line in helper.splitlines() if not line.startswith('#'))
        source = (APP/'vel_ctrl/vel_ctrl.c').read_text(encoding='utf-8')
        block = source.split('float err = s->target_ramp - s->vel_filt;', 1)[1].split('float sat;', 1)[0]
        block = 'float err = s->target_ramp - s->vel_filt;' + block
        block = re.sub(r'/\*.*?\*/', '', block, flags=re.S)
        preamble = '''typedef struct {float target_ramp,vel_filt,kp,kd,err_last,
            integral_deadband,i,ki; unsigned fast_target,integrator_hold;} State;'''
        parsed = c_parser.CParser().parse(preamble+helper+'\nvoid update(State *s,int axis){'+block+'}')
        self.functions = {node.decl.name: node for node in parsed.ext if isinstance(node, c_ast.FuncDef)}

    def expression(self, node, env):
        if isinstance(node, c_ast.ID): return env[node.name]
        if isinstance(node, c_ast.Constant):
            return f32(float(node.value.rstrip('fF'))) if node.type in ('float','double') else int(node.value.rstrip('uU'))
        if isinstance(node, c_ast.StructRef): return env[node.name.name][node.field.name]
        if isinstance(node, c_ast.TernaryOp):
            return self.expression(node.iftrue if self.expression(node.cond,env) else node.iffalse,env)
        if isinstance(node, c_ast.UnaryOp):
            value=self.expression(node.expr,env)
            if node.op=='-': return f32(-value)
            if node.op=='!': return not value
        if isinstance(node, c_ast.FuncCall):
            names=[p.name for p in self.functions[node.name.name].decl.type.args.params]
            local=dict(zip(names,[self.expression(x,env) for x in node.args.exprs]))
            _,value=self.statement(self.functions[node.name.name].body,local)
            return value
        if isinstance(node,c_ast.BinaryOp):
            left=self.expression(node.left,env)
            if node.op=='&&': return bool(left) and bool(self.expression(node.right,env))
            if node.op=='||': return bool(left) or bool(self.expression(node.right,env))
            right=self.expression(node.right,env)
            if node.op=='+': return f32(left+right)
            if node.op=='-': return f32(left-right)
            if node.op=='*': return f32(left*right)
            if node.op=='/': return f32(left/right)
            if node.op=='<': return left<right
            if node.op=='>': return left>right
            if node.op=='<=': return left<=right
            if node.op=='>=': return left>=right
            if node.op=='==': return left==right
        raise AssertionError('Unsupported C expression '+type(node).__name__)

    def statement(self,node,env):
        if node is None: return False,None
        if isinstance(node,c_ast.Compound):
            for child in node.block_items or []:
                done,value=self.statement(child,env)
                if done:return done,value
            return False,None
        if isinstance(node,c_ast.If):
            return self.statement(node.iftrue if self.expression(node.cond,env) else node.iffalse,env)
        if isinstance(node,c_ast.Return):return True,self.expression(node.expr,env)
        if isinstance(node,c_ast.Decl):
            if node.init is not None:env[node.name]=self.expression(node.init,env)
            return False,None
        raise AssertionError('Unsupported C statement '+type(node).__name__)

    def command(self,command,width):
        _,value=self.statement(self.functions['TT_IntegralCommand'].body,
                               dict(command=f32(command),deadband=f32(width)))
        return value

    def recovery(self,command,integral,width,stalled=0):
        _,value=self.statement(self.functions['TT_IntegralRecoveryDirection'].body,
            dict(command=f32(command),integral=f32(integral),deadband=f32(width),stalled=stalled))
        return value

    def band_release(self,command,integral,width,requested=1):
        _,value=self.statement(self.functions['TT_IntegralBandReleaseDirection'].body,
            dict(command=f32(command),integral=f32(integral),deadband=f32(width),requested=requested))
        return value

    def update(self,axis=0,**overrides):
        state=dict(target_ramp=.0005,vel_filt=0,kp=.4,kd=0,err_last=0,
                   integral_deadband=8*.5/3600,i=.3,ki=25.2,
                   fast_target=1,integrator_hold=0)
        state.update(overrides)
        env=dict(s={k:f32(v) for k,v in state.items()},axis=axis)
        self.statement(self.functions['update'].body,env)
        return {k:v for k,v in env.items() if k not in ('s','axis')}


class TerminalIntegralTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.c=CExpressions()

    def test_tolerance_only_changes_I_setpoint(self):
        new=self.c.update()
        old=self.c.update(integral_deadband=0)
        self.assertEqual(new['i_new'],f32(.3))
        self.assertGreater(old['i_new'],new['i_new'])
        self.assertEqual(new['p'],old['p'])
        self.assertEqual(new['d'],old['d'])

    def test_feedback_unwinds_both_directions(self):
        self.assertLess(self.c.update(vel_filt=.01)['i_new'],f32(.3))
        self.assertGreater(self.c.update(target_ramp=-.0005,i=-.3,vel_filt=-.01)['i_new'],f32(-.3))

    def test_opposing_position_correction_keeps_full_I_action(self):
        for command,bias in ((-.0005,.3),(.0005,-.3),(0,.3)):
            self.assertEqual(self.c.update(target_ramp=command,i=bias),
                             self.c.update(target_ramp=command,i=bias,integral_deadband=0))

    def test_rate_and_CH2_are_unchanged(self):
        for axis,fast in ((0,0),(2,1),(2,0)):
            self.assertEqual(self.c.update(axis=axis,fast_target=fast),
                             self.c.update(axis=axis,fast_target=fast,integral_deadband=0))

    def test_continuity_symmetry_no_command_reversal(self):
        rng=random.Random(8)
        for _ in range(3000):
            command=f32(rng.uniform(-.1,.1));width=f32(rng.uniform(0,.01))
            value=self.c.command(command,width)
            self.assertLessEqual(abs(value),abs(command))
            self.assertGreaterEqual(value*command,0)
            self.assertEqual(self.c.command(-command,width),-value)
            self.assertLessEqual(abs(self.c.command(command+1.e-7,width)-value),1.2e-7)

    def test_outside_inner_band_still_integrates(self):
        self.assertGreater(self.c.update(target_ramp=.01)['i_new'],f32(.3))
        self.assertLess(self.c.update(target_ramp=-.01,i=-.3)['i_new'],f32(-.3))

    def test_original_hold_fallback_still_holds(self):
        self.assertEqual(self.c.update(integrator_hold=1,vel_filt=.1)['i_new'],f32(.3))

    def test_band_release_handles_aligned_bias_and_zero_command(self):
        width=8*.5/3600
        for command in (0,.0005,-.0005):
            self.assertEqual(self.c.band_release(command,.38,width),-1)
            self.assertEqual(self.c.band_release(command,-.50,width),1)
        for cmd,bias,w,requested in ((0,.38,width,0),(.01,.38,width,1),
                                   (-.01,-.5,width,1),(0,.38,0,1),(0,0,width,1)):
            self.assertEqual(self.c.band_release(cmd,bias,w,requested),0)

    def test_band_release_is_symmetric_and_can_only_remove_bias(self):
        rng=random.Random(11);width=8*.5/3600
        for _ in range(3000):
            cmd=rng.uniform(-2*width,2*width);bias=rng.uniform(-.9,.9)
            direction=self.c.band_release(cmd,bias,width)
            self.assertEqual(self.c.band_release(-cmd,-bias,width),-direction)
            if direction:
                self.assertLess(direction*bias,0)
                self.assertLessEqual(abs(cmd),width+1e-10)
                changed=bias+direction*.02*.001
                accepted=0 if changed*bias<0 else changed
                self.assertLessEqual(abs(accepted),abs(bias))

    def test_early_unwind_only_removes_opposing_bias(self):
        band=8*.5/3600
        self.assertEqual(self.c.recovery(.0005,-.5,band),1)
        self.assertEqual(self.c.recovery(-.0005,.3,band),-1)
        for command,integral,width in ((.0005,.3,band),(-.0005,-.5,band),
                                      (0,.3,band),(.01,-.5,band),(.0005,-.5,0)):
            self.assertEqual(self.c.recovery(command,integral,width),0)
        self.assertEqual(self.c.recovery(0,.3,0,-1),-1) # original stalled hint preserved
        rng=random.Random(9)
        for _ in range(3000):
            command=rng.uniform(-.1,.1);bias=rng.uniform(-.8,.8)
            direction=self.c.recovery(command,bias,band)
            if direction:
                self.assertLess(direction*bias,0)
                self.assertGreater(direction*command,0)
                changed=bias+direction*.02*.001
                accepted=0 if changed*bias<0 else changed
                self.assertLessEqual(abs(accepted),abs(bias))


def recorded_exposure():
    c=CExpressions();results=[]
    for tag in ('warmhold_I2520_10_to100','holdon_I2520_100_to10'):
        path=FOLDER/(tag+'_capture_1khz.csv')
        if not path.is_file():continue  # Local hardware capture is optional.
        rows=list(csv.DictReader(path.open(encoding='utf-8',newline='')))
        differences=[];changed=0
        for row in rows:
            # Both selected D5 snapshots are after the reference ended. This
            # sums only the I-setpoint contribution removed on recorded input.
            # It does not integrate a new plant or predict a new landing error.
            command=float(row['command'])
            reduced=(c.command(command,8*.5/3600)
                     if command*float(row['i_candidate'])>0 else command)
            differences.append(25.2*(command-reduced)*.001)
            changed+=int(reduced!=command)
        results.append(dict(tag=tag,rows=len(rows),changed_I_setpoint_rows=changed,
                            removed_I_setpoint_integral_volts=sum(differences)))
    if not results:return
    result=dict(scope='Fixed recorded input exposure only; NOT predicted overshoot, motor or full ISR validation',
                source='Actual C helper and legacy I arithmetic parsed without compiling',snapshots=results)
    (Path(__file__).parent/'terminal_integral_replay.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(result,indent=2))


if __name__=='__main__':
    suite=unittest.defaultTestLoader.loadTestsFromTestCase(TerminalIntegralTests)
    result=unittest.TextTestRunner(verbosity=2).run(suite)
    if not result.wasSuccessful():sys.exit(1)
    recorded_exposure()
