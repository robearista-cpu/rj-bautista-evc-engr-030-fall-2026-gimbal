"""Standalone Gimbal Desk. Run with --demo to avoid opening hardware ports."""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import queue
import sys
import time
import traceback
import tkinter as tk
from tkinter import ttk

import matplotlib
matplotlib.use('TkAgg')
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
from serial.tools import list_ports

from controller import Controller
from demo import DemoLink
from geometry import GimbalGeometry, LIMITS
from rendering import DisplayPose, LiveCanvas
from transport import SerialLink, LinkWorker
from ble_transport import BleLink

AXES = ('Yaw / Z', 'Pitch / Y', 'Roll / X')
POSES = ('Ready to calibrate', 'Look straight', 'Look left', 'Look right', 'Look up', 'Look down', 'Calibration complete')


class GimbalDesk:
    def __init__(self, root, demo=False):
        self.root = root
        self.root.title('Gimbal Desk')
        self.root.geometry('1280x830')
        self.root.minsize(1080,740)
        self.root.configure(background='#edf2f7')
        self.closed = False
        self.link = None
        self.is_demo = False
        self.connected_port = ''
        self.controller = Controller(lambda wire: self.link.send(wire) if self.link else False)
        self.history = deque(maxlen=320)
        self.last_draw = -1e9
        self.last_demo = -1e9
        self.display_pose = DisplayPose()
        self.mesh_state = self.plot_state = None
        self.control_state = None
        self.history_revision = 0
        self.loaded_servo = self.loaded_head = -1
        self.loaded_speed = -1
        self.widgets_manual, self.widgets_head = [], []
        self.configure_style()
        self.build_ui()
        self.root.protocol('WM_DELETE_WINDOW',self.close)
        self.root.report_callback_exception = self.callback_error
        self.start(demo)
        self.root.after(30,self.tick)

    def configure_style(self):
        style = ttk.Style(self.root)
        style.theme_use('clam')
        style.configure('.',font=('Segoe UI',10),background='#edf2f7',foreground='#1c3145')
        style.configure('TButton',padding=(9,7),background='#e0eaf4')
        style.map('TButton',background=[('active','#c9dced')])
        style.configure('Primary.TButton',background='#176b89',foreground='white',font=('Segoe UI',11,'bold'))
        style.map('Primary.TButton',background=[('disabled','#c7d0d8'),('active','#125871')],foreground=[('disabled','#677785')])
        style.configure('Title.TLabel',font=('Segoe UI',15,'bold'))
        style.configure('Number.TLabel',font=('Segoe UI',18,'bold'))
        style.configure('Prompt.TLabel',font=('Segoe UI',17,'bold'),foreground='#176b89')
        style.configure('TNotebook.Tab',padding=(12,7))

    def button(self, parent, text, command, group=None, **kwargs):
        widget = ttk.Button(parent,text=text,command=command,**kwargs)
        if group is not None:
            group.append(widget)
        return widget

    def tab_page(self, title):
        # Keep every control reachable on smaller displays and at larger text scaling.
        outer = ttk.Frame(self.tabs)
        self.tabs.add(outer,text=title)
        outer.columnconfigure(0,weight=1)
        outer.rowconfigure(0,weight=1)
        canvas = tk.Canvas(outer,background='#edf2f7',highlightthickness=0,width=1)
        canvas.grid(row=0,column=0,sticky='nsew')
        scrollbar = ttk.Scrollbar(outer,orient='vertical',command=canvas.yview)
        scrollbar.grid(row=0,column=1,sticky='ns')
        canvas.configure(yscrollcommand=scrollbar.set)
        page = ttk.Frame(canvas,padding=10)
        item = canvas.create_window(0,0,window=page,anchor='nw')
        page.bind('<Configure>',lambda event:canvas.configure(scrollregion=canvas.bbox('all')))
        canvas.bind('<Configure>',lambda event:canvas.itemconfigure(item,width=event.width))
        return page

    def build_ui(self):
        header = tk.Frame(self.root,bg='#18384e',padx=18,pady=10)
        header.pack(fill='x')
        tk.Label(header,text='GIMBAL DESK',font=('Segoe UI',18,'bold'),bg='#18384e',fg='white').pack(side='left')
        tk.Label(header,text='Camera direction  /  Head tracking  /  Servo setup',font=('Segoe UI',10),bg='#18384e',fg='#c5dce8').pack(side='left',padx=22)
        connection = ttk.Frame(self.root,padding=(14,8))
        connection.pack(fill='x')
        ttk.Label(connection,text='Receiver').pack(side='left',padx=(0,6))
        self.port = tk.StringVar(value='Bluetooth')
        self.port_combo = ttk.Combobox(connection,textvariable=self.port,values=['Bluetooth','USB Auto'],state='readonly',width=12)
        self.port_combo.pack(side='left')
        self.button(connection,'Refresh',self.refresh_ports).pack(side='left',padx=5)
        self.button(connection,'Connect / retry',lambda:self.start(False)).pack(side='left')
        self.demo_button = self.button(connection,'Demo mode',lambda:self.start(True))
        self.demo_button.pack(side='left',padx=8)
        self.connection_text = tk.StringVar(value='Looking for receiver…')
        ttk.Label(connection,textvariable=self.connection_text,font=('Segoe UI',10,'bold')).pack(side='left',padx=12)
        # Allocate the status bar before the expanding plot; otherwise Tk can clip it.
        self.status = tk.StringVar()
        ttk.Label(self.root,textvariable=self.status,wraplength=1030,padding=(15,8),font=('Segoe UI',10)).pack(side='bottom',fill='x')
        body = ttk.Frame(self.root,padding=(10,0,12,5))
        body.pack(fill='both',expand=True)
        body.columnconfigure(0,weight=1)
        body.rowconfigure(0,weight=1)
        plots = ttk.Frame(body)
        plots.grid(row=0,column=0,sticky='nsew')
        side = ttk.Frame(body,width=365)
        side.grid(row=0,column=1,sticky='nsew',padx=(10,0))
        side.grid_propagate(False)
        side.columnconfigure(0,weight=1)
        side.rowconfigure(0,weight=1)
        self.tabs = ttk.Notebook(side)
        self.tabs.grid(row=0,column=0,sticky='nsew')
        manual = self.tab_page('Manual')
        head = self.tab_page('Head setup')
        guide = self.tab_page('Guide')
        self.build_manual(manual)
        self.build_head(head)
        guide_text = (
            'CONNECT\nPower the receiver and headset. Bluetooth connects this app directly to C3-Gimbal-RX; '
            'the headset keeps its own Bluetooth connection. No USB data cable or bridge is needed. '
            'USB Auto is an optional backup.\n\n'
            'HEAD TRACKING\nCalibrate straight, left, right, up, and down. Then look in your new forward direction '
            'and press Recenter & track, or the headset button. Every headset press sets a new forward direction.\n\n'
            'MANUAL CONTROL\nJog in small steps. Edit minimum, center, and maximum, then Save travel limits. '
            'These limits also apply to head tracking. Manual commands pause tracking.\n\n'
            'DEMO\nAll data and device replies are simulated. Pose capture uses stable example poses. '
            'Demo changes last only for this run.\n\n'
            'FIRMWARE\nUse the updated receiver for PC Bluetooth and the matching headset for its recenter button. '
            'This app does not flash your boards.\n\n'
            'The 3D view shows commanded position, not a measured shaft angle. '
            'Closing the app leaves independent head tracking running; an unfinished calibration is cancelled.'
        )
        ttk.Label(guide,text=guide_text,wraplength=320,justify='left').pack(anchor='w')
        self.recenter_button = self.button(side,'Recenter & track',lambda:self.controller.key('i'),style='Primary.TButton')
        self.recenter_button.grid(row=1,column=0,sticky='ew',pady=(10,6))
        stopbar = ttk.Frame(side)
        stopbar.grid(row=2,column=0,sticky='ew')
        stopbar.columnconfigure((0,1),weight=1)
        self.hold_button = self.button(stopbar,'Hold',lambda:self.controller.key('x'))
        self.hold_button.grid(row=0,column=0,sticky='ew',padx=(0,3))
        self.release_button = self.button(stopbar,'Release pulses',lambda:self.controller.key('v'))
        self.release_button.grid(row=0,column=1,sticky='ew',padx=(3,0))
        self.build_plots(plots)
        self.refresh_ports()

    def build_manual(self, frame):
        frame.columnconfigure((0,1),weight=1)
        ttk.Label(frame,text='Move the gimbal',style='Title.TLabel').grid(row=0,column=0,columnspan=2,sticky='w')
        ttk.Label(frame,text='Jog pauses head tracking.',wraplength=320).grid(row=1,column=0,columnspan=2,sticky='w',pady=(2,8))
        self.pan_text, self.tilt_text = tk.StringVar(value='Pan —'), tk.StringVar(value='Tilt —')
        ttk.Label(frame,textvariable=self.pan_text,style='Number.TLabel').grid(row=2,column=0,pady=4)
        ttk.Label(frame,textvariable=self.tilt_text,style='Number.TLabel').grid(row=2,column=1,pady=4)
        self.jog_buttons = []
        for axis in (1,2):
            row = ttk.Frame(frame)
            row.grid(row=3,column=axis-1,sticky='ew',padx=3)
            row.columnconfigure((0,1),weight=1)
            for column,sign in enumerate((-1,1)):
                button = self.button(row,'−' if sign<0 else '+',lambda a=axis,s=sign:self.jog(a,s),self.widgets_manual)
                button.grid(row=0,column=column,sticky='ew',padx=2)
                self.jog_buttons.append(button)
        stepbar = ttk.Frame(frame)
        stepbar.grid(row=4,column=0,columnspan=2,sticky='ew',pady=9)
        ttk.Label(stepbar,text='Step').pack(side='left')
        self.step_size = tk.StringVar(value='5')
        self.step_combo = ttk.Combobox(stepbar,textvariable=self.step_size,values=('1','5','10'),state='readonly',width=5)
        self.step_combo.pack(side='left',padx=8)
        ttk.Label(stepbar,text='degrees').pack(side='left')
        self.widgets_manual.append(self.step_combo)
        self.button(frame,'Move to saved centers',lambda:self.controller.servo(4),self.widgets_manual).grid(row=5,column=0,columnspan=2,sticky='ew')
        ttk.Separator(frame).grid(row=6,column=0,columnspan=2,sticky='ew',pady=14)
        ttk.Label(frame,text='Servo travel limits',style='Title.TLabel').grid(row=11,column=0,columnspan=2,sticky='w')
        limits = ttk.Frame(frame)
        limits.grid(row=12,column=0,columnspan=2,sticky='ew',pady=8)
        for col,name in enumerate(('','Minimum','Center','Maximum')):
            ttk.Label(limits,text=name).grid(row=0,column=col,padx=3,pady=4)
        self.servo_vars = [tk.StringVar(value=str(v)) for v in (0,90,180,-90,90,270)]
        for axis in range(2):
            ttk.Label(limits,text=('Pan','Tilt')[axis]).grid(row=axis+1,column=0,sticky='w')
            for col in range(3):
                widget = ttk.Spinbox(limits,textvariable=self.servo_vars[axis*3+col],from_=-90,to=270,width=6)
                widget.grid(row=axis+1,column=col+1,padx=3,pady=5)
                self.widgets_manual.append(widget)
        endpoint = ttk.Frame(frame)
        endpoint.grid(row=13,column=0,columnspan=2,sticky='ew',pady=3)
        self.endpoint_names = ('Pan minimum','Pan center','Pan maximum','Tilt minimum','Tilt center','Tilt maximum')
        self.endpoint_var = tk.StringVar(value='Pan maximum')
        choice = ttk.Combobox(endpoint,textvariable=self.endpoint_var,values=self.endpoint_names,state='readonly',width=16)
        choice.pack(side='left',expand=True,fill='x')
        self.widgets_manual.append(choice)
        self.button(endpoint,'−',lambda:self.edit_endpoint(-1),self.widgets_manual,width=3).pack(side='left',padx=3)
        self.button(endpoint,'+',lambda:self.edit_endpoint(1),self.widgets_manual,width=3).pack(side='left')
        self.save_servo_button = self.button(frame,'Save travel limits',self.save_limits,self.widgets_manual,style='Primary.TButton')
        self.save_servo_button.grid(row=14,column=0,columnspan=2,sticky='ew',pady=9)
        ttk.Label(frame,text='Edit fields, then Save. Minimum < center < maximum. Range: −90° to 270°.',wraplength=320).grid(row=15,column=0,columnspan=2,sticky='w')
        ttk.Separator(frame).grid(row=10,column=0,columnspan=2,sticky='ew',pady=12)
        ttk.Label(frame,text='Servo speed',style='Title.TLabel').grid(row=7,column=0,columnspan=2,sticky='w')
        speedbar = ttk.Frame(frame)
        speedbar.grid(row=8,column=0,columnspan=2,sticky='ew',pady=6)
        self.speed_var = tk.StringVar(value='35')
        self.speed_input = ttk.Spinbox(speedbar,textvariable=self.speed_var,from_=5,to=100,increment=5,width=6)
        self.speed_input.pack(side='left')
        ttk.Label(speedbar,text='°/second').pack(side='left',padx=6)
        self.speed_button = self.button(speedbar,'Save speed',self.save_speed)
        self.speed_button.pack(side='right')
        self.speed_note = tk.StringVar(value='Reading receiver speed…')
        ttk.Label(frame,textvariable=self.speed_note,wraplength=320).grid(row=9,column=0,columnspan=2,sticky='w')

    def build_head(self, frame):
        frame.columnconfigure((0,1),weight=1)
        ttk.Label(frame,text='Head movement mapping',style='Title.TLabel').grid(row=0,column=0,columnspan=2,sticky='w',pady=(0,8))
        self.axis_vars = [tk.StringVar(value=AXES[i]) for i in (0,1)]
        self.reverse_vars = [tk.BooleanVar() for _ in range(2)]
        for i,name in enumerate(('Pan input','Tilt input')):
            ttk.Label(frame,text=name).grid(row=1,column=i,sticky='w')
            choice = ttk.Combobox(frame,textvariable=self.axis_vars[i],values=AXES,state='readonly',width=13)
            choice.grid(row=2,column=i,sticky='ew',padx=3,pady=4)
            self.widgets_head.append(choice)
            reverse = ttk.Checkbutton(frame,text='Reverse',variable=self.reverse_vars[i],command=lambda i=i:self.reverse_limits(i))
            reverse.grid(row=3,column=i,sticky='w',pady=(0,8))
            self.widgets_head.append(reverse)
        ttk.Label(frame,text='Head angles for full travel (degrees)',wraplength=320).grid(row=4,column=0,columnspan=2,sticky='w')
        self.head_vars = [tk.StringVar(value=str(v)) for v in (90,90,180,180)]
        for i,name in enumerate(('Pan +','Pan −','Tilt +','Tilt −')):
            row,col = 5+(i//2)*2,i%2
            ttk.Label(frame,text=name).grid(row=row,column=col,sticky='w',pady=(4,0))
            widget = ttk.Spinbox(frame,textvariable=self.head_vars[i],from_=5,to=360,increment=5,width=10)
            widget.grid(row=row+1,column=col,sticky='ew',padx=3,pady=(0,4))
            self.widgets_head.append(widget)
        self.button(frame,'Save axes and head limits',self.save_head,self.widgets_head).grid(row=9,column=0,columnspan=2,sticky='ew',pady=5)
        ttk.Separator(frame).grid(row=10,column=0,columnspan=2,sticky='ew',pady=9)
        self.auto_axes = tk.BooleanVar(value=True)
        auto = ttk.Checkbutton(frame,text='Auto-detect axes during calibration',variable=self.auto_axes)
        auto.grid(row=11,column=0,columnspan=2,sticky='w')
        self.widgets_head.append(auto)
        self.begin_button = self.button(frame,'Calibrate head movement',self.begin_calibration,style='Primary.TButton')
        self.begin_button.grid(row=12,column=0,columnspan=2,sticky='ew',pady=7)
        self.prompt = tk.StringVar(value='Connect the headset')
        ttk.Label(frame,textvariable=self.prompt,style='Prompt.TLabel',wraplength=320).grid(row=13,column=0,columnspan=2,pady=5)
        self.pose_hint = tk.StringVar(value='')
        ttk.Label(frame,textvariable=self.pose_hint,wraplength=320).grid(row=14,column=0,columnspan=2,pady=(0,5))
        self.capture_button = self.button(frame,'Capture pose',lambda:self.controller.head(4))
        self.capture_button.grid(row=15,column=0,sticky='ew',padx=(0,3))
        self.cancel_button = self.button(frame,'Cancel',lambda:self.controller.head(5))
        self.cancel_button.grid(row=15,column=1,sticky='ew',padx=(3,0))

    def build_plots(self, parent):
        self.pose_title = tk.StringVar(value='Waiting for receiver · camera pose unavailable')
        tk.Label(parent,textvariable=self.pose_title,font=('Segoe UI',10),bg='#f8fafc',fg='#1c3145').pack(fill='x')
        self.figure = Figure(figsize=(8,7),dpi=100,facecolor='#f8fafc')
        self.scene = self.figure.add_axes([.04,.43,.92,.54],projection='3d')
        self.scene.set(xlim=LIMITS[0],ylim=LIMITS[1],zlim=LIMITS[2],xlabel='Forward',ylabel='Left',zlabel='Up')
        self.scene.set_box_aspect((1,1,1))
        self.scene.view_init(elev=24,azim=42)
        self.scene.tick_params(labelsize=7)
        self.scene.text(1.25,0,-.32,'Forward',fontsize=8,color='#566874')
        self.geometry = GimbalGeometry()
        faces,colors = self.geometry.mesh()
        self.gimbal_mesh = Poly3DCollection(faces,facecolors=colors,edgecolors='#314553',linewidths=.45,zsort='average')
        self.scene.add_collection3d(self.gimbal_mesh)
        self.angle_axis = self.figure.add_axes([.09,.10,.38,.23])
        self.accel_axis = self.figure.add_axes([.58,.10,.38,.23])
        self.angle_axis.set(title='Head orientation',ylabel='Degrees',xlabel='Seconds ago',xlim=(-15,0),ylim=(-185,185))
        self.accel_axis.set(title='Acceleration',ylabel='m/s²',xlabel='Seconds ago',xlim=(-15,0),ylim=(-12,12))
        self.angle_lines, self.accel_lines = [], []
        for i,color in enumerate(('#197ea3','#e18a26','#40956d')):
            self.angle_lines.append(self.angle_axis.plot([],[],color=color,label=('Yaw','Pitch','Roll')[i],linewidth=1.3)[0])
            self.accel_lines.append(self.accel_axis.plot([],[],color=color,label=('X','Y','Z')[i],linewidth=1.3)[0])
        for axis in (self.angle_axis,self.accel_axis):
            axis.grid(alpha=.2)
            axis.tick_params(labelsize=7)
            axis.legend(loc='upper left',ncol=3,fontsize=7,framealpha=1)
        self.canvas = FigureCanvasTkAgg(self.figure,master=parent)
        self.canvas.get_tk_widget().pack(fill='both',expand=True)
        self.scene.set_title('',fontsize=10,pad=4)
        self.live_canvas = LiveCanvas(self.canvas, [self.gimbal_mesh,
            *self.angle_lines, *self.accel_lines,
            *self.angle_axis.spines.values(), *self.accel_axis.spines.values()],
            [self.angle_axis.get_legend(), self.accel_axis.get_legend()])

    def refresh_ports(self):
        try:
            self.port_combo['values'] = ['Bluetooth','USB Auto'] + [p.device for p in list_ports.comports()]
        except Exception:
            self.port_combo['values'] = ['Bluetooth','USB Auto']

    def start(self, demo):
        if self.link:
            self.link.stop(self.controller.closing_wire())
            if isinstance(self.link,LinkWorker):
                self.link.join(.6)
        self.controller.connection(False)
        self.history.clear()
        self.history_revision += 1
        self.display_pose.clear()
        self.is_demo = demo
        self.connection_text.set('DEMO · simulated data' if demo else 'Looking for receiver…')
        choice = self.port.get()
        self.link = DemoLink() if demo else BleLink() if choice=='Bluetooth' else SerialLink('Auto' if choice=='USB Auto' else choice)
        if not demo:
            self.link.start()

    def jog(self, axis, sign):
        self.controller.servo(3,[axis,sign*int(self.step_size.get())])

    def edit_endpoint(self, sign):
        try:
            index = self.endpoint_names.index(self.endpoint_var.get())
            value = float(self.servo_vars[index].get()) + sign*int(self.step_size.get())
            if not math.isfinite(value):
                raise ValueError()
            self.servo_vars[index].set(str(int(max(-90,min(270,round(value))))))
            self.controller.message = 'Endpoint edited. Press Save travel limits to apply it.'
        except ValueError:
            self.controller.message = 'Enter a valid endpoint value first.'

    def save_limits(self):
        try:
            values = [float(v.get()) for v in self.servo_vars]
            self.controller.servo(2,values)
        except ValueError:
            self.controller.message = 'Enter valid whole-degree servo limits.'

    def save_speed(self):
        try:
            self.controller.motion(float(self.speed_var.get()))
        except (ValueError,OverflowError):
            self.controller.message = 'Enter a whole-number speed from 5 to 100 degrees/second.'

    def selected_mapping(self):
        axes = [(AXES.index(v.get())+1)*(-1 if reverse.get() else 1) for v,reverse in zip(self.axis_vars,self.reverse_vars)]
        return axes + [round(float(v.get())*100) for v in self.head_vars]

    def save_head(self):
        try:
            self.controller.head(2,self.selected_mapping())
        except (ValueError,OverflowError):
            self.controller.message = 'Enter valid head angles from 5 to 360 degrees.'

    def reverse_limits(self, axis):
        a,b = self.head_vars[axis*2:axis*2+2]
        first = a.get()
        a.set(b.get()); b.set(first)

    def begin_calibration(self):
        try:
            mapping = self.selected_mapping()
            if not self.auto_axes.get() and abs(mapping[0]) == abs(mapping[1]):
                self.controller.message = 'Choose different pan and tilt axes.'
                return
            self.controller.head(3,mapping,self.auto_axes.get())
        except (ValueError,OverflowError):
            self.controller.message = 'Check the selected axes and head-angle fields.'

    @staticmethod
    def enabled(widget, value):
        if isinstance(widget,ttk.Combobox):
            widget.configure(state='readonly' if value else 'disabled')
        else:
            widget.state(['!disabled'] if value else ['disabled'])

    @staticmethod
    def text(variable, value):
        if variable.get() != value:
            variable.set(value)

    def sync_controls(self):
        model = self.controller
        pending = model.commands.pending
        state = (model.fresh,model.head_fresh,model.servo_revision,model.head_revision,
                 model.limits is not None,model.mapping is not None,model.busy,model.step,
                 (pending.kind,pending.operation) if pending else None,
                 self.step_size.get(),model.message,self.is_demo,
                 model.speed,model.speed_revision,model.speed_unavailable)
        if state == self.control_state:
            return
        self.control_state = state
        if model.speed is not None and self.loaded_speed != model.speed_revision:
            self.loaded_speed = model.speed_revision
            self.speed_var.set(str(model.speed))
        speed_ready = model.fresh and model.speed is not None and not model.busy and not model.calibrating
        self.enabled(self.speed_input,speed_ready)
        self.enabled(self.speed_button,speed_ready)
        self.speed_note.set(f'Saved: {model.speed}°/s · Both axes, manual and head tracking.' if model.speed is not None else
                            'Receiver firmware update needed for speed control.' if model.speed_unavailable else
                            'Connect the receiver to read its saved speed.')
        if model.limits is not None and self.loaded_servo != model.servo_revision:
            self.loaded_servo = model.servo_revision
            for variable,value in zip(self.servo_vars,model.limits):
                variable.set(str(value))
        if model.mapping is not None and self.loaded_head != model.head_revision:
            self.loaded_head = model.head_revision
            for i in range(2):
                self.axis_vars[i].set(AXES[abs(model.mapping[i])-1])
                self.reverse_vars[i].set(model.mapping[i]<0)
            for variable,value in zip(self.head_vars,model.mapping[2:]):
                variable.set(f'{value/100:g}')
        manual_ready = model.fresh and model.limits is not None and not model.busy and not model.calibrating
        head_ready = model.head_fresh and model.mapping is not None and not model.busy
        for widget in self.widgets_manual:
            self.enabled(widget,manual_ready)
        for widget in self.widgets_head:
            self.enabled(widget,head_ready and not model.calibrating)
        self.enabled(self.begin_button,head_ready)
        self.enabled(self.capture_button,head_ready and model.calibrating)
        pending = model.commands.pending
        self.enabled(self.cancel_button,model.fresh and (model.calibrating or (pending and pending.kind=='H' and pending.operation in (3,4))))
        self.enabled(self.recenter_button,head_ready and not model.calibrating)
        self.enabled(self.hold_button,model.fresh)
        self.enabled(self.release_button,model.fresh)
        self.prompt.set(POSES[model.step] if model.head_fresh and model.mapping else 'Waiting for headset')
        self.pose_hint.set(f'Step {model.step} of 5 · Hold still for capture' if model.calibrating else 'Each pose defines a full-travel direction.')
        self.begin_button.configure(text='Restart calibration' if model.calibrating else 'Calibrate head movement')
        step = self.step_size.get()
        for widget,sign in zip(self.jog_buttons,('−','+','−','+')):
            widget.configure(text=sign+step+'°')
        self.status.set(('Demo: ' if self.is_demo else '')+model.message)

    def render(self):
        model = self.controller
        frame = model.frame
        now = time.monotonic()
        if model.fresh:
            mode = {0:'Hold',1:'Head tracking',2:'Manual / hold',4:'Pulses released'}[frame[5]]
            prefix = 'DEMO · simulated' if self.is_demo else 'Connected · '+self.connected_port
            self.text(self.connection_text,prefix+' · '+mode)
        visible = model.fresh and frame[5] != 4
        self.text(self.pan_text,f'Pan {frame[1]:.0f}°' if model.fresh else 'Pan —')
        self.text(self.tilt_text,f'Tilt {frame[2]:.0f}°' if model.fresh else 'Tilt —')
        centers = [model.limits[1],model.limits[4]] if model.limits else [90,90]
        if visible:
            pan,tilt = self.display_pose.update(frame[0],frame[1],frame[2],centers,now)
        else:
            self.display_pose.clear()
            pan,tilt = 90,90
        mesh_state = (pan,tilt,*centers,visible)
        changed = mesh_state != self.mesh_state
        if changed:
            faces,colors = self.geometry.mesh(pan,tilt,centers,visible)
            self.gimbal_mesh.set_verts(faces)
            self.gimbal_mesh.set_facecolors(colors)
            self.mesh_state = mesh_state
        if not model.fresh:
            title = 'Waiting for receiver · camera pose unavailable'
        elif frame[5] == 4:
            title = 'Pulses released · camera pose unknown'
        else:
            title = f'{"SIMULATED" if self.is_demo else "Commanded"} camera · Pan {frame[1]:.0f}°  Tilt {frame[2]:.0f}°'
        self.text(self.pose_title,title)
        plots_changed = self.plot_state != self.history_revision
        if plots_changed:
            if self.history:
                history = np.array(self.history)
                times = history[:,0]-history[-1,0]
                for i in range(3):
                    self.angle_lines[i].set_data(times,history[:,i+1])
                    self.accel_lines[i].set_data(times,history[:,i+4])
            else:
                for line in self.angle_lines+self.accel_lines:
                    line.set_data([],[])
            self.plot_state = self.history_revision
            changed = True
        if changed or self.live_canvas.background is None:
            self.live_canvas.draw(None if plots_changed else self.scene.bbox)

    def tick(self):
        if self.closed:
            return
        if self.is_demo and time.monotonic()-self.last_demo >= .05:
            self.last_demo = time.monotonic()
            self.link.tick()
        for _ in range(400):
            try:
                kind,value = self.link.events.get_nowait()
            except queue.Empty:
                break
            if kind == 'connected':
                self.connected_port = value
                self.controller.connection(True)
                self.connection_text.set('DEMO · simulated data' if self.is_demo else f'Connected · {value}')
            elif kind == 'disconnected':
                self.controller.connection(False)
                self.history.clear()
                self.history_revision += 1
                self.display_pose.clear()
                self.connection_text.set('Disconnected · retrying…')
            elif kind == 'status':
                if not self.controller.fresh:
                    self.controller.message = value
            elif kind == 'frame':
                frame_kind,values = value
                self.controller.receive(frame_kind,values)
                if frame_kind == 'G3':
                    t = values[0]/1000
                    if self.history and t <= self.history[-1][0]:
                        self.history.clear()
                    data = values[10:16] if values[7] else [math.nan]*6
                    self.history.append((t,*data))
                    self.history_revision += 1
        self.controller.tick()
        self.sync_controls()
        now = time.monotonic()
        if now-self.last_draw >= 1/30:
            self.last_draw = now
            self.render()
        # Include drawing time in the frame budget. Keep processing input between
        # frames, without accumulating old frames when the window is busy.
        wait = math.ceil((self.last_draw+1/30-time.monotonic())*1000)
        self.root.after(max(1,min(16,wait)),self.tick)

    def callback_error(self, *exc):
        self.controller.message = 'Could not complete that action. Check the entered values or reconnect.'
        self.status.set(self.controller.message)
        if sys.stderr:
            traceback.print_exception(*exc)

    def close(self):
        if self.closed:
            return
        self.closed = True
        if self.link:
            self.link.stop(self.controller.closing_wire())
            if isinstance(self.link,LinkWorker):
                self.link.join(.6)
        self.root.destroy()


def smoke_test(app, report):
    """Exercise the packaged GUI through its own controls using Demo only."""
    started = time.monotonic()
    stage = 0
    captures = 0
    results = []
    app.link.automatic = False
    def advance():
        nonlocal stage,captures
        try:
            if time.monotonic()-started > 35:
                raise AssertionError('GUI smoke test timed out')
            model = app.controller
            if model.busy or model.limits is None or model.mapping is None or model.speed is None:
                app.root.after(100,advance)
                return
            if stage == 0:
                app.speed_var.set('20'); app.speed_button.invoke(); stage = .5
            elif stage == .5 and model.speed == 20:
                results.append('speed save and receiver confirmation')
                app.jog_buttons[1].invoke(); stage = 1
            elif stage == 1 and model.frame[1] == 95:
                results.append('manual button and receiver feedback')
                app.servo_vars[2].set('185'); app.save_servo_button.invoke(); stage = 2
            elif stage == 2 and model.limits[2] == 185:
                results.append('saved endpoint')
                app.tabs.select(1); app.begin_button.invoke(); stage = 3
            elif stage == 3:
                if model.step in range(1,6):
                    app.capture_button.invoke(); captures += 1
                elif model.step == 6:
                    assert captures == 5
                    results.append('five-pose calibration')
                    app.recenter_button.invoke(); stage = 4
            elif stage == 4 and model.frame[8] == 1:
                results.append('recenter and tracking feedback')
                app.release_button.invoke(); stage = 5
            elif stage == 5 and model.frame[5] == 4:
                results.append('release pulses')
                app.render()
                Path(report).write_text(json.dumps({'ok':True,'checks':results,'frozen':bool(getattr(sys,'frozen',False))},indent=2))
                app.close(); return
            app.root.after(150,advance)
        except Exception:
            Path(report).write_text(json.dumps({'ok':False,'checks':results,'error':traceback.format_exc()},indent=2))
            app.close()
    app.root.after(500,advance)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--demo',action='store_true')
    parser.add_argument('--smoke-test',metavar='REPORT_JSON')
    parser.add_argument('--benchmark',metavar='REPORT_JSON')
    args = parser.parse_args()
    root = tk.Tk()
    app = GimbalDesk(root,demo=args.demo or bool(args.smoke_test) or bool(args.benchmark))
    if args.smoke_test:
        smoke_test(app,args.smoke_test)
    elif args.benchmark:
        from benchmark import benchmark
        benchmark(app,args.benchmark)
    root.mainloop()


if __name__ == '__main__':
    main()
