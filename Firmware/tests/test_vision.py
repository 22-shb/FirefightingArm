"""Run the supplied camera script against deterministic SDK I/O stubs."""
from pathlib import Path
import ast
import importlib.util
import sys
import types
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[2]


class Obj:
    def __init__(self,cls,x,y,score):
        self.class_id=cls;self.x=x-10;self.y=y-10;self.w=self.h=20;self.score=score


class Runtime:
    def __init__(self,frames,commands):
        self.commands=iter(commands);self.frames=frames;self.index=0;self.wire=[];self.clock=-.051

    def read(self):
        self.index+=1
        return types.SimpleNamespace(draw_rect=lambda *a,**k:None,draw_string=lambda *a,**k:None)

    def detect(self,frame,**kwargs):
        assert kwargs==dict(conf_th=.25,iou_th=.45,fit='contain')
        return self.frames[self.index-1]

    def monotonic(self):
        self.clock+=.051
        return self.clock

    def sdk(self):
        model=types.SimpleNamespace(labels=['box','lid'],input_format=lambda:'rgb',detect=self.detect)
        def camera_factory(w,h,fmt):
            assert (w,h,fmt)==(640,360,'rgb')
            return types.SimpleNamespace(read=self.read)
        def uart_factory(device,baud):
            assert (device,baud)==('/dev/ttyS0',115200)
            return types.SimpleNamespace(write_str=self.wire.append,read=lambda:next(self.commands,b""))
        return types.SimpleNamespace(
            app=types.SimpleNamespace(need_exit=lambda:self.index>=len(self.frames)),
            camera=types.SimpleNamespace(Camera=camera_factory),
            display=types.SimpleNamespace(Display=lambda:types.SimpleNamespace(show=lambda frame:None)),
            image=types.SimpleNamespace(COLOR_GREEN='green',COLOR_RED='red',COLOR_WHITE='white',Fit=types.SimpleNamespace(FIT_CONTAIN='contain')),
            nn=types.SimpleNamespace(YOLO11=lambda **kwargs:model),
            uart=types.SimpleNamespace(UART=uart_factory))


def run_camera(frames,rate=.051,commands=()):
    runtime=Runtime(frames,commands)
    spec=importlib.util.spec_from_file_location('camera_under_test',ROOT/'Vision/main.py')
    module=importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules,{'maix':runtime.sdk()}):
        spec.loader.exec_module(module)
    if rate==.051:
        module.time=types.SimpleNamespace(monotonic=runtime.monotonic)
    else:
        tick=iter(i*rate for i in range(len(frames)))
        module.time=types.SimpleNamespace(monotonic=lambda:next(tick))
    with patch.object(module.os.path,'isfile',return_value=True):
        module.main()
    return runtime.wire


class CameraTests(unittest.TestCase):
    def test_actual_script_emits_c_controller_fixture(self):
        frames=[[Obj(0,430,125,.8),Obj(1,500,200,.99)],
                [Obj(0,420,120,.6),Obj(0,440,135,.95)],
                [Obj(1,500,200,.99)], [Obj(0,400,105,.9)]]
        wire=run_camera(frames,commands=[b"",b"SEL,BO",b"X\n",b""])
        self.assertEqual(wire,['L1,500,200\n','L1,-1,-1\n','B1,-1,-1\n','B1,400,105\n'])
        (ROOT/'Firmware/tests/output/camera-wire.txt').write_bytes(''.join(wire).encode('ascii'))

    def test_empty_frame_emits_negative_pair(self):
        self.assertEqual(run_camera([[]]),['L1,-1,-1\n'])

    def test_filters_other_class_and_can_reset_to_lid(self):
        frames=[[Obj(0,400,105,.99),Obj(1,320,180,.75)]]*3
        self.assertEqual(run_camera(frames,commands=[b"SEL,BOX\n",b"garbage\n",b"SEL,LID\n"]),
                         ['B1,400,105\n','B1,400,105\n','L1,320,180\n'])

    def test_rate_limit_is_respected(self):
        self.assertEqual(len(run_camera([[Obj(0,400,105,.9)]]*10,rate=.01)),2)

    def test_camera_source_parses(self):
        ast.parse((ROOT/'Vision/main.py').read_text(encoding='utf-8-sig'))

    def test_protocol_ranges_and_reference(self):
        protocol=(ROOT/'Firmware/App/vision_protocol.h').read_text(encoding='utf-8')
        config=(ROOT/'Firmware/App/fire_config.h').read_text(encoding='utf-8')
        self.assertIn('#define VISION_FRAME_WIDTH 640',protocol)
        self.assertIn('#define VISION_FRAME_HEIGHT 360',protocol)
        self.assertIn('#define FIRE_REFERENCE_X 400',config)
        self.assertIn('#define FIRE_REFERENCE_Y 359',config)


if __name__=='__main__':unittest.main(verbosity=2)
