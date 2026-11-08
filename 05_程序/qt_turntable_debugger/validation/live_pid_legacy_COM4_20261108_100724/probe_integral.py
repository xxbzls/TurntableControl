"""Bounded old-core PI / frozen-I / PI comparison, CH0 only, no Flash."""
from pathlib import Path
import copy
import json
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'position-tools-20261106'))
from live_ch0_tuning import TuningRun, Port, control, query, fine_pid, capture_command
from compare_Ihigh import debug_rate


class Probe(TuningRun):
    def pid(self, ki):
        self.send(fine_pid(2, (.4, ki, 0)), 'CH0 diagnostic Ki '+str(ki)+'; old core retains I when Ki=0')
        self.send(query(), 'Verify all CH0 speed PID values')
        self.pump(.6, True)
        for key, value in [('velocity_kp',.4), ('velocity_ki',ki), ('velocity_kd',0)]:
            if abs(self.p[0][key]-value)>1e-5:
                raise RuntimeError('PID readback mismatch: '+key)

    def execute(self):
        result = {}
        self.port = Port()
        self.ignore_ch2_position = True
        try:
            self.pump(1.3)
            self.require()
            if not (self.d[0]['enabled'] and self.basic['status2']&32 and abs(self.d[0]['command'])<1e-4):
                raise RuntimeError('Both enabled, zero-rate start required')
            for key, value in dict(velocity_kp=.4,velocity_ki=.66,velocity_kd=0,lpf=.5,shape=1,
                                   velocity_acc=10,velocity_jerk=10).items():
                if abs(self.p[0][key]-value)>1e-5:
                    raise RuntimeError('Unexpected initial '+key)
            result['initial'] = copy.deepcopy(dict(debug=self.d, parameters=self.p, basic=self.basic))
            self.initial = dict(angle0=self.d[0]['angle'],angle2=self.basic['angle2'],enabled2=True)
            self.displacement_bound = 45
            self.armed = True
            self.send(debug_rate(30), 'D0 faster observation; D7 off')
            self.pump(.5, True)
            self.zero()
            for direction, label in [(1,'positive'),(-1,'negative')]:
                self.send(control(0x69,direction,10), 'CH0 '+label+' 1deg/s diagnostic')
                self.pump(5, True)
                for phase, ki, seconds in [('PI_before',.66,8), ('frozen_I',0,12), ('PI_after',.66,8)]:
                    self.pid(ki)
                    self.event('stage_start',stage=phase,p=.4,ki=ki)
                    stem = phase+'_'+label
                    self.event(stem+'_measurement_start')
                    self.pump(seconds, True)
                    self.event(stem+'_measurement_end')
                    if phase=='frozen_I' and direction==1:
                        old = self.p[0]['capture_id']
                        self.send(capture_command(0), 'Record CH0 frozen-I 1kHz; enables retained')
                        self.pump(2.2, True)
                        self.send(query(), 'Read diagnostic capture ID')
                        self.pump(.5, True)
                        ident = self.p[0]['capture_id']
                        if ident == old:
                            raise RuntimeError('Capture ID unchanged')
                        self.send(capture_command(1,ident), 'Freeze diagnostic record')
                        self.pump(.5, True)
                        self.event('frozen_I_capture',capture_id=ident)
            # PI is restored before each zero-rate handover, including reverse.
                self.zero()
                self.pump(2, True)
            result['status'] = 'completed'
        except BaseException as error:
            result.update(status='failed',error=repr(error))
            if self.armed:
                try:
                    self.send(control(0x62), 'GUARD stop CH0 only')
                    self.pump(.4)
                except Exception as stop:
                    result['stop_error'] = repr(stop)
        finally:
            try:
                self.send(debug_rate(10), 'Restore D0 default')
                self.send(fine_pid(2,(.4,.66,0)), 'Restore baseline speed PID RAM only')
                self.send(query(), 'Final readback')
                self.pump(.7)
            except Exception as error:
                result['restore_error'] = repr(error)
            result.update(debug=self.d,parameters=self.p,basic=self.basic,events=self.events,tx=self.tx)
            self.raw.close()
            self.port.close()
            self.path.with_suffix('.outcome.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
            print('RESULT',json.dumps(dict(status=result.get('status'),error=result.get('error'),debug=self.d.get(0))),flush=True)


if __name__=='__main__':
    Probe(Path(__file__).resolve().parent, 'integral_freeze_diagnostic').execute()
