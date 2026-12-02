function test_servo_viewer()
  graphics_toolkit('qt');
  addpath(fullfile(fileparts(mfilename('fullpath')),'..','octave'));
  f=figure('visible','off'); cleanup=onCleanup(@() close(f));
  [ui,~]=gimbal_servo_controls('create',f,true);
  last=[100 90 90 1500 1500 0 0 0 0 0 0 0 0 0 0 0];
  [ui,cmd]=gimbal_servo_controls('tick',ui,0,last,true,false);
  assert(strncmp(cmd,'@S,1,',5));
  [ui,~]=gimbal_servo_controls('reply',ui,[100 ui.pending(2) 1 0 0 90 180 -90 90 270 90 90]);
  assert(strcmp(get(ui.jog(1),'enable'),'on')); % No headset is required.
  setappdata(f,'servo-action','limit+');
  [ui,cmd]=gimbal_servo_controls('tick',ui,.1,last,true,false);
  assert(isempty(cmd) && str2double(get(ui.limit(3),'string'))==185);
  setappdata(f,'servo-action','pan+');
  [ui,cmd]=gimbal_servo_controls('tick',ui,.2,last,true,false);
  assert(ui.pending(1)==3 && all(ui.pending(3:4)==[1 5]));
  [ui,retry]=gimbal_servo_controls('tick',ui,2.3,last,true,false);
  assert(strcmp(cmd,retry));
  [ui,~]=gimbal_servo_controls('reply',ui,[100 ui.pending(2) 3 0 0 90 180 -90 90 270 95 90]);
  assert(str2double(get(ui.limit(3),'string'))==185); % Preserve unsaved endpoint edits.
  setappdata(f,'servo-action','save');
  [ui,cmd]=gimbal_servo_controls('tick',ui,2.4,last,true,false);
  assert(ui.pending(1)==2 && ui.pending(5)==185);
  [ui,~]=gimbal_servo_controls('reply',ui,[100 ui.pending(2) 2 0 0 90 185 -90 90 270 95 90]);
  assert(ui.settings(3)==185);
  set(ui.limit(1),'string','100'); setappdata(f,'servo-action','save');
  [ui,cmd]=gimbal_servo_controls('tick',ui,2.5,last,true,false);
  assert(isempty(cmd));
  [ui,cmd]=gimbal_servo_controls('tick',ui,2.6,last,true,true);
  assert(strcmp(get(ui.jog(1),'enable'),'off'));
  [~,tail,~,~,rows]=gimbal_frames('',sprintf('SC1,100,42,2,0,0,90,185,-90,90,270,'));
  [~,tail,~,~,rows]=gimbal_frames(tail,sprintf('95,90\nSC1,100,43,2,0,100,90,185,-90,90,270,90,90\n'));
  assert(size(rows,1)==1 && rows(2)==42 && isempty(tail));
  disp('Servo viewer tests passed: independent manual control, step editing, retries, save, calibration interlock, parser.');
end
