"""Explicitly simulated receiver, with the same ASCII commands and replies."""
import math
import queue
import time
from protocol import servo_limits, head_limits


class DemoLink:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.events = queue.Queue()
        self.events.put(('connected', 'Demo'))
        self.start = self.previous = self.clock()
        self.limits = [0,90,180,-90,90,270]
        self.mapping = [1,2,4500,4500,3000,3000]
        self.position = [90.,90.]
        self.target = [90,90]
        self.mode = 0
        self.step = 0
        self.neutral = [0.,0.,0.]
        self.capture = None
        self.last = {}
        self.automatic = True
        self.headset = True
        self.speed = 35

    def angles(self):
        if 1 <= self.step <= 5:
            poses = [[0,0,0], [45,0,0], [-45,0,0], [0,30,0], [0,-30,0]]
            p = poses[self.step-1]
            values = [0.,0.,0.]
            values[abs(self.mapping[0])-1] = p[0]*(1 if self.mapping[0]>0 else -1)
            values[abs(self.mapping[1])-1] = p[1]*(1 if self.mapping[1]>0 else -1)
            return values
        t = self.clock()-self.start
        return [32*math.sin(t*.42), 22*math.sin(t*.61), 8*math.sin(t*.31)] if self.automatic else [0.,0.,0.]

    def reply(self, kind, operation, request, result=0):
        ms = int((self.clock()-self.start)*1000)
        values = ((ms,request,operation,result,self.speed) if kind == 'M' else
                  (ms,request,operation,result,*self.limits,*self.target) if kind == 'S' else
                  (ms,request,operation,result,self.step,*self.mapping))
        self.last[kind] = (request, (kind+'C1', values))
        self.events.put(('frame', (kind+'C1', values)))

    def send(self, wire):
        if wire in (b'i', b'x', b'v'):
            if wire == b'i':
                self.neutral = self.angles()
                self.target = [self.limits[1], self.limits[4]]
                self.mode = 1
            else:
                self.mode = 4 if wire == b'v' else 0
                self.target = [round(v) for v in self.position]
                if self.step in range(1,6):
                    self.step = 0
                    self.capture = None
                    if 'H' in self.last:
                        request, (_, old) = self.last['H']
                        self.reply('H', old[2], request, 8)
            return True
        parts = wire.decode().strip().split(',')
        kind = parts[0][1:]
        operation, request, *args = map(int, parts[1:])
        if kind in self.last and self.last[kind][0] == request:
            self.events.put(('frame', self.last[kind][1]))
            return True
        result = 0
        if kind == 'M':
            if operation == 2:
                if len(args)!=1 or not 5 <= args[0] <= 100:
                    result = 1
                else:
                    self.speed = args[0]
        elif kind == 'S':
            if operation != 1 and 1 <= self.step <= 5:
                result = 3
            elif operation == 2:
                if not servo_limits(args):
                    result = 1
                else:
                    self.limits = args[:]
                    self.target = [max(args[i*3],min(args[i*3+2],round(self.position[i]))) for i in range(2)]
                    if self.mode != 4:
                        self.mode = 2
            elif operation in (3,5):
                axis, amount = args[:2]
                if axis not in (1,2):
                    result = 1
                else:
                    i = axis-1
                    if self.mode != 2:
                        self.target = [round(v) for v in self.position]
                    self.mode = 2
                    value = self.target[i]+amount if operation == 3 else amount
                    self.target[i] = max(self.limits[i*3], min(self.limits[i*3+2],value))
            elif operation == 4:
                self.mode = 2
                self.target = [self.limits[1],self.limits[4]]
        else:
            requested_step, *mapping = args
            if not self.headset:
                result = 9
            elif operation == 2:
                if head_limits(mapping):
                    self.mapping = mapping
                    self.mode = 0
                    self.target = [round(v) for v in self.position]
                else:
                    result = 3
            elif operation == 3:
                if mapping[0] and mapping[1]:
                    self.mapping[:2] = mapping[:2]
                self.step = 1
                self.mode = 0
                self.capture = None
                self.target = [round(v) for v in self.position]
            elif operation == 4:
                if requested_step != self.step or not 1 <= self.step <= 5:
                    result = 4
                else:
                    self.capture = (self.clock()+.6, operation, request)
                    result = 1
            elif operation == 5:
                self.step = 0
                self.capture = None
                result = 8
        self.reply(kind, operation, request, result)
        return True

    def tick(self):
        now = self.clock()
        if self.capture and now >= self.capture[0]:
            _, operation, request = self.capture
            self.capture = None
            self.step += 1
            if self.step == 6:
                self.mapping[2:] = [4500,4500,3000,3000]
            self.reply('H',operation,request)
        angles = self.angles()
        if self.mode == 1:
            for i in range(2):
                selected = self.mapping[i]
                value = (angles[abs(selected)-1]-self.neutral[abs(selected)-1]) * (1 if selected>0 else -1)
                limit = self.mapping[2+i*2+(value<0)]/100
                fraction = max(-1,min(1,value/limit))
                low,center,high = self.limits[i*3:i*3+3]
                self.target[i] = round(center+fraction*(high-center if fraction>=0 else center-low))
        dt = min(.1,now-self.previous)
        self.previous = now
        if self.mode != 4:
            for i in range(2):
                self.position[i] += max(-self.speed*dt,min(self.speed*dt,self.target[i]-self.position[i]))
        pan,tilt = [round(v) for v in self.position]
        pulses = [0,0] if self.mode == 4 else [1000+round(v*1000/180) for v in (pan,tilt)]
        ms = int((now-self.start)*1000)
        values = (ms,pan,tilt,*pulses,self.mode,int(self.headset),int(self.headset),int(self.mode==1),ms,
                  *angles,0.,9.80665*math.sin(math.radians(angles[2])),9.80665*math.cos(math.radians(angles[2])))
        self.events.put(('frame',('G3',values)))

    def stop(self, close_wire=b''):
        pass
