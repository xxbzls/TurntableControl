"""Execute the actual C feedback-area helper with a typed AST interpreter.

No C/Keil/Qt compilation. Checks sample timing and recorded-input conservation,
not mechanical stability or predicted positioning performance.
"""
from pathlib import Path
from dataclasses import dataclass
import csv
import collections
import ctypes
import json
import math
import re
import unittest
from pycparser import c_ast, c_parser

BASE=Path(__file__).resolve().parents[3]
HEADER=BASE/'转台程序20261028/H743_baseApp/Core/App/vel_ctrl/vel_integral_feedback.h'
DATA=Path(__file__).resolve().parents[1]/'live_pid_legacy_COM4_20261108_100724'
M=1<<25
f32=lambda value:ctypes.c_float(value).value
ALIASES={'uint8_t':'u8','uint16_t':'u16','uint32_t':'u32','int32_t':'i32',
         'unsigned int':'u32','int':'i32','float':'float','double':'double','void':'void'}


@dataclass
class Value:
    value:object
    kind:str


def cast(value,kind):
    v=value.value if isinstance(value,Value) else value
    if kind=='ptr':return Value(v,kind)
    if kind=='float':v=f32(v)
    elif kind=='double':v=float(v)
    elif kind.startswith('u'):v=int(v)&((1<<int(kind[1:]))-1)
    elif kind=='i32':v=ctypes.c_int32(int(v)).value
    return Value(v,kind)


def typename(node):
    if isinstance(node,c_ast.PtrDecl):return 'ptr'
    if isinstance(node,c_ast.TypeDecl):return typename(node.type)
    return ALIASES[' '.join(node.names)]


class ActualC:
    def __init__(self):
        source=re.sub(r'/\*.*?\*/','',HEADER.read_text(encoding='utf-8'),flags=re.S)
        source='\n'.join(x for x in source.splitlines() if not x.startswith('#'))
        preamble='typedef unsigned char uint8_t;typedef unsigned short uint16_t;typedef unsigned int uint32_t;typedef int int32_t;'
        ast=c_parser.CParser().parse(preamble+source)
        self.functions={x.decl.name:x for x in ast.ext if isinstance(x,c_ast.FuncDef)}
        struct=next(x.type.type for x in ast.ext if isinstance(x,c_ast.Typedef) and x.name=='TT_IntegralFeedback')
        self.fields={x.name:typename(x.type) for x in struct.decls}

    def binary(self,op,left,right):
        a,b=left.kind,right.kind
        if a in ('u8','u16'):a='i32'
        if b in ('u8','u16'):b='i32'
        kind='double' if 'double' in (a,b) else 'float' if 'float' in (a,b) else 'u32' if 'u32' in (a,b) else 'i32'
        av,bv=cast(left,kind).value,cast(right,kind).value
        if op in ('<','>','<=','>=','==','!='):
            value={'<':av<bv,'>':av>bv,'<=':av<=bv,'>=':av>=bv,'==':av==bv,'!=':av!=bv}[op]
            return cast(value,'i32')
        if op=='+':v=av+bv
        elif op=='-':v=av-bv
        elif op=='*':v=av*bv
        elif op=='/':v=av/bv
        elif op=='&':v=av&bv
        elif op=='<<':v=av<<bv;kind=a
        elif op=='>>':v=av>>bv;kind=a
        else:raise AssertionError('Unsupported operator '+op)
        return cast(v,kind)

    def expr(self,n,e):
        if isinstance(n,c_ast.ID):return e[n.name]
        if isinstance(n,c_ast.StructRef):return e[n.name.name].value[n.field.name]
        if isinstance(n,c_ast.Constant):
            kind=ALIASES[n.type]
            return cast(float(n.value.rstrip('fF')) if kind in ('float','double') else int(n.value.rstrip('uUlL'),0),kind)
        if isinstance(n,c_ast.Cast):return cast(self.expr(n.expr,e),typename(n.to_type.type))
        if isinstance(n,c_ast.UnaryOp):
            v=self.expr(n.expr,e)
            if n.op=='!':return cast(not v.value,'i32')
            if n.op=='-':return cast(-v.value,v.kind)
        if isinstance(n,c_ast.BinaryOp):
            left=self.expr(n.left,e)
            if n.op=='&&':return cast(bool(left.value) and bool(self.expr(n.right,e).value),'i32')
            if n.op=='||':return cast(bool(left.value) or bool(self.expr(n.right,e).value),'i32')
            return self.binary(n.op,left,self.expr(n.right,e))
        if isinstance(n,c_ast.TernaryOp):return self.expr(n.iftrue if self.expr(n.cond,e).value else n.iffalse,e)
        raise AssertionError('Unsupported expression '+type(n).__name__)

    def statement(self,n,e):
        if n is None:return False,None
        if isinstance(n,c_ast.Compound):
            for item in n.block_items or []:
                done,value=self.statement(item,e)
                if done:return done,value
            return False,None
        if isinstance(n,c_ast.If):return self.statement(n.iftrue if self.expr(n.cond,e).value else n.iffalse,e)
        if isinstance(n,c_ast.Return):return True,self.expr(n.expr,e)
        if isinstance(n,c_ast.Decl):
            e[n.name]=cast(self.expr(n.init,e) if n.init is not None else 0,typename(n.type));return False,None
        if isinstance(n,c_ast.Assignment):
            owner,key=(e,n.lvalue.name) if isinstance(n.lvalue,c_ast.ID) else (e[n.lvalue.name.name].value,n.lvalue.field.name)
            value=self.expr(n.rvalue,e)
            if n.op!='=':value=self.binary(n.op[:-1],owner[key],value)
            owner[key]=cast(value,owner[key].kind);return False,None
        raise AssertionError('Unsupported statement '+type(n).__name__)

    def call(self,name,*values):
        fn=self.functions[name];args=fn.decl.type.args.params
        env={p.name:cast(v,typename(p.type)) for p,v in zip(args,values)}
        _,value=self.statement(fn.body,env)
        return value.value if value is not None else None

    def memory(self):return {name:cast(0,kind) for name,kind in self.fields.items()}


C=ActualC()


def recorded(tag):
    path=DATA/(tag+'_1khz.csv');rows=list(csv.DictReader(path.open(newline='',encoding='utf-8')))
    m=C.memory();old_area=new_area=0.0
    first=rows[0]
    for index,row in enumerate(rows):
        v=float(row['velocity'])
        area=C.call('TT_IntegralFeedbackStep',m,int(row['raw']),int(row['seq']),v,.5)
        if index:old_area+=v*.001;new_area+=area
    delta=(float(rows[-1]['angle'])-float(first['angle'])+180)%360-180
    boundary=.001*(float(rows[-1]['velocity'])-float(first['velocity']))
    pending=m['predicted_area'].value
    result=dict(tag=tag,rows=len(rows),old_resolved_area_error_arcsec=(old_area+boundary-delta-pending)*3600,
        new_resolved_area_error_arcsec=(new_area+boundary-delta-pending)*3600,
        unconfirmed_prediction_at_end_arcsec=pending*3600,
        scope='Actual C helper on fixed historical samples; NOT new motor response')
    result['sample_sequence_deltas']=dict(collections.Counter(
        (int(b['seq'])-int(a['seq']))%65536 for a,b in zip(rows,rows[1:])))
    return result


class FeedbackTests(unittest.TestCase):
    def test_constant_speed_repeat_pair_has_no_integral_pulse(self):
        m=C.memory();position=100000;seq=0;v=f32(5*360000/M);area=v*.001
        C.call('TT_IntegralFeedbackStep',m,position,seq,v,.5)
        for delta in [1,1,0,2,1]*100:
            seq=(seq+delta)%65536;position=(position+5*delta)%M
            value=C.call('TT_IntegralFeedbackStep',m,position,seq,v,.5)
            self.assertAlmostEqual(value,area,places=16)
            self.assertEqual(f32(.3+25.2*(v*.001-value)),f32(.3))

    def test_consecutive_samples_keep_legacy_path(self):
        m=C.memory()
        for k in range(100):
            value=C.call('TT_IntegralFeedbackStep',m,k,100+k,f32(k*.001),.5)
            self.assertEqual(m['corrected'].value,0)
            self.assertEqual(value,f32(k*.001)*.001)

    def test_wrap_and_negative_displacement(self):
        m=C.memory();C.call('TT_IntegralFeedbackStep',m,2,65535,0,.5)
        area=C.call('TT_IntegralFeedbackStep',m,M-2,1,-.001,.5)
        expected=-4*360/M-.001*(f32(-.001)-0)
        self.assertAlmostEqual(area,expected,places=15)
        self.assertEqual(m['corrected'].value,1)

    def test_reset_and_rejected_gap_discard_prediction(self):
        m=C.memory();C.call('TT_IntegralFeedbackStep',m,0,1,1,.5)
        C.call('TT_IntegralFeedbackStep',m,0,1,1,.5)
        self.assertGreater(m['predicted_area'].value,0)
        self.assertEqual(C.call('TT_IntegralFeedbackStep',m,10000,22,0,.5),0)
        self.assertEqual(m['predicted_area'].value,0)
        C.call('TT_IntegralFeedbackReset',m)
        self.assertEqual(m['ready'].value,0)
        self.assertEqual(C.call('TT_IntegralFeedbackStep',m,1234,100,.1,.5),f32(.1)*.001)
        self.assertEqual(m['corrected'].value,0)

    def test_recorded_repeats_are_reconciled(self):
        for tag in ('friction_id_rate002_positive_zero45','friction_id_rate002_negative_zero45'):
            if not (DATA/(tag+'_1khz.csv')).is_file():self.skipTest('Local hardware capture not available: '+tag)
            result=recorded(tag)
            self.assertGreater(abs(result['old_resolved_area_error_arcsec']),.0001)
            self.assertLess(abs(result['new_resolved_area_error_arcsec']),.0001)

    def test_recorded_consecutive_baseline_is_preserved(self):
        tag='I2520_rate_positive_zero_hold45'
        if not (DATA/(tag+'_1khz.csv')).is_file():self.skipTest('Local hardware capture not available: '+tag)
        result=recorded(tag)
        self.assertLess(abs(result['new_resolved_area_error_arcsec']),.0001)
        self.assertAlmostEqual(result['new_resolved_area_error_arcsec'],result['old_resolved_area_error_arcsec'],places=8)


if __name__=='__main__':
    result=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(FeedbackTests))
    if not result.wasSuccessful():raise SystemExit(1)
    records=[recorded(tag) for tag in ('I2520_rate_positive_zero_hold45','friction_id_rate002_positive_zero45','friction_id_rate002_negative_zero45')
             if (DATA/(tag+'_1khz.csv')).is_file()]
    if not records:raise SystemExit(0)
    (Path(__file__).parent/'integral_feedback_replay.json').write_text(json.dumps(dict(
        scope='Typed interpretation of actual C; no compilation, ISR or plant validation',records=records),indent=2),encoding='utf-8')
    print(json.dumps(records))
