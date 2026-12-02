function result = gimbal_live(port, duration, calibration)
  % 'demo' runs offline, 'ble' uses the PC telemetry bridge, 'COM5' uses receiver USB.
  if nargin < 1, port = 'demo'; end
  port=char(port);
  if nargin < 2, duration = Inf; end
  if nargin < 3, calibration = [90 90 1 1]; end
  isOctave=exist('OCTAVE_VERSION','builtin')~=0;
  if isOctave
    if ~any(strcmp(available_graphics_toolkits(),'qt'))
      error('Open the GNU Octave GUI with the Qt graphics toolkit to run this viewer.');
    end
    graphics_toolkit('qt');
  end
  demo = strcmpi(port, 'demo');
  wireless = strcmpi(port, 'ble');
  if ~demo
    if isOctave, pkg('load','instrument-control'); end
    if wireless
      if isOctave
        dev=udpport('LocalHost','127.0.0.1','LocalPort',47625,'Timeout',0.1);
      else
        dev=udpport('byte','IPV4','LocalHost','127.0.0.1','LocalPort',47625,'Timeout',0.1);
      end
    else
      dev = serialport(port, 115200);
      flush(dev);
    end
  end
  if demo, source='Synthetic demo';
  elseif wireless, source='Bluetooth';
  else, source=port; end
  f1 = figure('name',['Camera direction | ' source], 'numbertitle','off','color','w', ...
              'units','normalized','position',[.02 .16 .65 .72]);
  ax = axes('parent',f1,'position',[.06 .25 .54 .65]); hold(ax,'on'); grid(ax,'on');
  axis(ax,'equal'); axis(ax,[-2.3 2.3 -2.3 2.3 -1.55 3.1]); view(ax,[42 24]);
  xlabel(ax,'X / forward'); ylabel(ax,'Y / left'); zlabel(ax,'Z / up');
  boxmesh(ax,[1.3 1.15 .22],[0 0 -.11],[.35 .38 .42]);
  [panbox,P] = boxmesh(ax,[.76 .62 .6],[0 0 .30],[.1 .52 .65]);
  [tiltbox,T] = boxmesh(ax,[.50 .88 .45],[0 0 0],[.95 .57 .13]);
  [camera,C] = boxmesh(ax,[.87 .54 .41],[.54 0 .10],[.19 .26 .39]);
  [lens,L] = boxmesh(ax,[.2 .29 .25],[1.04 0 .10],[.15 .71 .69]);
  pivot = [0 0 .77];
  quiver3(ax,0,0,.04,1.9,0,0,0,'color',[.42 .44 .47],'linewidth',1.5);
  text(ax,1.7,0,-.10,'Forward');
  ray = quiver3(ax,0,0,pivot(3),1,0,0,0,'color',[.83 .22 .16],'linewidth',3);
  mobile = {panbox,tiltbox,camera,lens,ray};
  for item=mobile, set(item{1},'visible','off'); end
  ht = title(ax,'Waiting for receiver');
  details = uicontrol(f1,'style','text','units','normalized','position',[.05 .105 .57 .095], ...
                      'backgroundcolor','w','string','Waiting for telemetry');
  [headUI,~]=gimbal_head_controls('create',f1,~demo && ~wireless);
  [servoUI,~]=gimbal_servo_controls('create',f1,~demo && ~wireless);
  set([headUI.panel headUI.status],'visible','off');
  uicontrol(f1,'style','popupmenu','string',{'Manual servos / travel limits','Head calibration / axes'}, ...
    'value',1,'units','normalized','position',[.64 .945 .35 .045], ...
    'backgroundcolor','w','foregroundcolor',[.1 .15 .2], ...
    'callback',@(h,e) setappdata(f1,'control-tab',get(h,'value')));
  if ~demo && ~wireless
    names = {'Resume BLE','Hold','Release pulses'}; keys = 'rxv';
    for i=1:3
      buttons(i)=uicontrol(f1,'style','pushbutton','string',names{i},'units','normalized', ...
                'position',[.055+(i-1)*.195 .025 .18 .065], ...
                'userdata',keys(i),'callback',@(h,e) setappdata(f1,'command',get(h,'userdata')));
    end
  end
  f2=[];  % Open the IMU window when head telemetry actually arrives.
  clock0=tic(); lastFrame=-Inf; lastDraw=-Inf; previousTime=-Inf;
  buffer=''; history=zeros(0,7); count=0; last=[];
  lastStick=[];
  while isgraphics(f1) && (isempty(f2) || isgraphics(f2)) && toc(clock0)<duration
    now=toc(clock0); chunk='';
    if demo
      if now-lastDraw >= .05
        headAngles=[55*sin(.6*now),35*sin(.9*now),12*sin(.4*now)];
        demoPose=round([90+headAngles(1),90+headAngles(2)]);
        ms=floor(now*1000); us=1000+round(demoPose*1000/180);
        values=[ms demoPose us 1 1 1 1 ms headAngles 0 0 9.80665];
        chunk=['G3' sprintf(',%.5f',values) char(10)];
      end
    else
      if ~wireless && isappdata(f1,'command')
        cmd=getappdata(f1,'command'); rmappdata(f1,'command'); write(dev,uint8(cmd),'uint8');
      end
      n=dev.NumBytesAvailable;
      if n>0
        bytes=read(dev,n,'uint8'); chunk=char(bytes(:)');
      end
    end
    [rows,buffer,sticks,headRows,servoRows]=gimbal_frames(buffer,chunk);
    if ~isempty(sticks), lastStick=sticks(end,:); end
    if ~isempty(headRows), [headUI,~]=gimbal_head_controls('reply',headUI,headRows,now); end
    if ~isempty(servoRows), [servoUI,~]=gimbal_servo_controls('reply',servoUI,servoRows); end
    if isappdata(f1,'control-tab')
      selected=getappdata(f1,'control-tab'); rmappdata(f1,'control-tab');
      if selected==1, manualVisible='on'; headVisible='off';
      else, manualVisible='off'; headVisible='on'; end
      set([servoUI.panel servoUI.status],'visible',manualVisible);
      set([headUI.panel headUI.status],'visible',headVisible);
    end
    if isempty(f2) && any(rows(:,8)==1)
      f2 = figure('name',['Head IMU | ' source],'numbertitle','off','color','w', ...
              'units','normalized','position',[.69 .16 .30 .72]);
      aa = subplot(2,1,1,'parent',f2); hold(aa,'on'); grid(aa,'on');
      ab = subplot(2,1,2,'parent',f2); hold(ab,'on'); grid(ab,'on');
      colors = [.10 .47 .69; .93 .45 .12; .17 .60 .42];
      for i=1:3
        angles(i)=plot(aa,NaN,NaN,'color',colors(i,:),'linewidth',1.4);
        accel(i)=plot(ab,NaN,NaN,'color',colors(i,:),'linewidth',1.4);
      end
      legend(aa,{'Yaw','Pitch','Roll'},'location','northeast'); ylabel(aa,'Degrees'); ylim(aa,[-185 185]);
      legend(ab,{'X','Y','Z'},'location','northeast'); ylabel(ab,'m/s²'); xlabel(ab,'Receiver time (s)');
      hi = title(aa,'Waiting for head IMU'); title(ab,'Acceleration, including gravity');
    end
    if ~isempty(rows)
      for k=1:size(rows,1)
        s=rows(k,:); t=s(1)/1000;
        if t<=previousTime, history=zeros(0,7); end
        data=s(11:16); if ~s(8), data(:)=NaN; end
        history(end+1,:)=[t data]; previousTime=t;
      end
      history=history(history(:,1)>=t-12,:);
      last=s; lastFrame=now; lastDraw=now; count=count+size(rows,1);
      if ~demo && ~wireless
        if s(8), set(buttons(1),'string','Zero + track','userdata','i');
        else, set(buttons(1),'string','Resume BLE','userdata','r'); end
      end
      viewCalibration=calibration;
      if nargin<3 && servoUI.configured, viewCalibration(1:2)=servoUI.settings([2 5]); end
      [rp,rc,d]=gimbal_pose(s(2),s(3),viewCalibration);
      set(panbox,'vertices',P*rp'); set(tiltbox,'vertices',T*rc'+pivot);
      set(camera,'vertices',C*rc'+pivot); set(lens,'vertices',L*rc'+pivot);
      origin=pivot+[1.14 0 .10]*rc';
      set(ray,'xdata',origin(1),'ydata',origin(2),'zdata',origin(3), ...
              'udata',d(1),'vdata',d(2),'wdata',d(3));
      modes={'Hold','Remote active','Local override','Unknown','Pulses released'};
      if s(6)==4
        for item=mobile, set(item{1},'visible','off'); end
        set(ht,'string','Pulses released | camera pose unknown');
      else
        for item=mobile, set(item{1},'visible','on'); end
        set(ht,'string',sprintf('%s | command-based pose   •   Pan %.0f°   Tilt %.0f°',source,s(2),s(3)));
      end
      mode=modes{min(5,max(1,round(s(6))+1))};
      set(details,'string',sprintf('%s   |   Pan %.0f µs   Tilt %.0f µs   |   Camera direction [%.2f, %.2f, %.2f]', ...
          mode,s(4),s(5),d(1),d(2),d(3)));
      if s(6)==4, set(details,'string','Both PWM outputs released'); end
      if ~isempty(f2)
        for j=1:3
          set(angles(j),'xdata',history(:,1),'ydata',history(:,1+j));
          set(accel(j),'xdata',history(:,1),'ydata',history(:,4+j));
        end
        span=[max(0,t-12) max(12,t+.05)]; xlim(aa,span); xlim(ab,span);
        if ~s(8), label='Waiting for fresh head IMU samples';
        elseif s(9), label='Head IMU | tracking';
        else, label='Head IMU | viewing head motion'; end
        set(hi,'string',[source '   •   ' label]);
      end
    elseif now-lastFrame>.8
      if wireless
        if isempty(last), label='Waiting for Bluetooth gimbal feedback';
        else, label='Gimbal feedback stale'; end
        for item=mobile, set(item{1},'visible','off'); end
        set(details,'string','Waiting for fresh receiver feedback from the Bluetooth bridge');
      elseif isempty(last), label='Waiting for receiver USB telemetry';
      else, label='USB telemetry stale | last received pose'; end
      set(ht,'string',label); if ~isempty(f2), set(hi,'string',label); end
    end
    freshHead=~isempty(last) && now-lastFrame<.8 && logical(last(8));
    [headUI,headCommand]=gimbal_head_controls('tick',headUI,now,freshHead);
    if ~isempty(headCommand) && ~demo && ~wireless, write(dev,uint8(headCommand),'uint8'); end
    headBusy=(headUI.step>=1 && headUI.step<=5) || ...
      (~isempty(headUI.pending) && headUI.pending(1)~=1);
    [servoUI,servoCommand]=gimbal_servo_controls('tick',servoUI,now,last, ...
      ~isempty(last) && now-lastFrame<.8,headBusy);
    if ~isempty(servoCommand) && ~demo && ~wireless, write(dev,uint8(servoCommand),'uint8'); end
    drawnow(); pause(.012);
  end
  [headUI,headCommand]=gimbal_head_controls('close',headUI);
  if ~isempty(headCommand) && ~demo && ~wireless
    try, write(dev,uint8(headCommand),'uint8'); catch, end
  end
  if ~demo, clear dev; end
  figures=f1;
  if ~isempty(f2), figures(end+1)=f2; end
  result=struct('frames',count,'last',last,'lastStick',lastStick,'figures',figures,'headSettings',headUI.settings);
  result.servoLimits=servoUI.settings;
  if ~isgraphics(f1) || (~isempty(f2) && ~isgraphics(f2))
    if isgraphics(f1), close(f1); end
    if ~isempty(f2) && isgraphics(f2), close(f2); end
  end
end

function [h,V]=boxmesh(ax,sz,ctr,color)
  V=[-1 -1 -1;1 -1 -1;1 1 -1;-1 1 -1;-1 -1 1;1 -1 1;1 1 1;-1 1 1].*(sz/2)+ctr;
  faces=[1 4 3 2;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8];
  h=patch(ax,'faces',faces,'vertices',V,'facecolor',color,'edgecolor',color*.55);
end
