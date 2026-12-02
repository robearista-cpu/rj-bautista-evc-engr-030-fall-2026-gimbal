function [ui, command] = gimbal_head_controls(action, ui, varargin)
  % Settings are acknowledged by the head ESP32 before the UI reports success.
  command='';
  switch action
    case 'create'
      fig=ui; writable=varargin{1};
      panel=uipanel('parent',fig,'title','Head tracking','units','normalized', ...
                    'position',[.64 .16 .35 .78],'backgroundcolor','w');
      ui=struct('fig',fig,'writable',writable,'configured',false,'step',0, ...
        'pending',[],'sent',0,'retries',0,'lastQuery',-Inf,'sequence',randi(1000000000), ...
        'settings',[1 2 9000 9000 18000 18000],'fresh',false);
      ui.panel=panel;
      label(panel,'Pan input',[.04 .90 .42 .05]);
      label(panel,'Tilt input',[.54 .90 .42 .05]);
      choices={'Yaw / Z','Pitch / Y','Roll / X'};
      ui.pan=uicontrol(panel,'style','popupmenu','string',choices,'value',1,'units','normalized', ...
                       'position',[.04 .84 .42 .06],'tag','pan-axis','backgroundcolor','w','foregroundcolor',[.1 .15 .2]);
      ui.tilt=uicontrol(panel,'style','popupmenu','string',choices,'value',2,'units','normalized', ...
                        'position',[.54 .84 .42 .06],'tag','tilt-axis','backgroundcolor','w','foregroundcolor',[.1 .15 .2]);
      ui.panReverse=uicontrol(panel,'style','checkbox','string','Reverse','units','normalized', ...
                              'position',[.04 .78 .42 .05],'backgroundcolor','w');
      ui.tiltReverse=uicontrol(panel,'style','checkbox','string','Reverse','units','normalized', ...
                               'position',[.54 .78 .42 .05],'backgroundcolor','w');
      label(panel,'Head angles for full servo travel',[.04 .70 .92 .06]);
      captions={'Pan +','Pan -','Tilt +','Tilt -'};
      for k=1:4
        x=.04+.50*mod(k-1,2); y=.61-.14*floor((k-1)/2);
        label(panel,[captions{k} ' (degrees)'],[x y+.035 .42 .05]);
        ui.limit(k)=uicontrol(panel,'style','edit','string','90','units','normalized', ...
                              'position',[x y-.025 .42 .06],'backgroundcolor','w','foregroundcolor',[.1 .15 .2]);
      end
      set(ui.panReverse,'callback',@(src,data) reverse_limits(ui.limit(1:2)));
      set(ui.tiltReverse,'callback',@(src,data) reverse_limits(ui.limit(3:4)));
      ui.apply=button(panel,fig,'Apply axes and limits','apply',[.04 .355 .92 .065]);
      ui.auto=uicontrol(panel,'style','checkbox','string','Auto-detect axes in calibration','value',1, ...
                        'units','normalized','position',[.04 .285 .92 .055],'backgroundcolor','w');
      ui.begin=button(panel,fig,'Calibrate head movement','begin',[.04 .215 .92 .065]);
      ui.prompt=label(panel,'Connect the receiver over USB',[.04 .105 .92 .10]);
      set(ui.prompt,'fontweight','bold','horizontalalignment','center');
      ui.capture=button(panel,fig,'Capture pose','capture',[.04 .025 .55 .065]);
      ui.cancel=button(panel,fig,'Cancel','cancel',[.64 .025 .32 .065]);
      ui.status=label(fig,'Waiting for head controller',[.65 .025 .33 .12]);
      ui=show_settings(ui);
      ui=enable_controls(ui);
    case 'reply'
      rows=varargin{1}; now=varargin{2};
      for k=1:size(rows,1)
        row=rows(k,:);
        if isempty(ui.pending)
          % A button press or step timeout can cancel the last completed request.
          if row(2)~=ui.sequence || row(4)~=8, continue; end
        elseif row(2)~=ui.pending(2)
          continue;
        end
        if row(4)==1
          ui.sent=now;
          set(ui.status,'string','Hold still while this pose is captured...');
          continue;
        end
        ui.pending=[];
        ui.step=row(5);
        if ismember(row(4),[0 8]) && all(abs(row(6:7))>=1) && all(row(8:11)>=500)
          ui.settings=row(6:11);
          ui.configured=true;
          ui=show_settings(ui);
        end
        messages={'Settings received.','Capturing...', ...
          'Wait for stable IMU readings, then try again.', ...
          'Choose different axes and head limits from 5 to 360 degrees.', ...
          'Calibration step changed. Follow the current prompt.', ...
          'Head moved during capture. Hold still and capture again.', ...
          'Use clear opposite poses of at least 5 degrees. Start again at straight.', ...
          'Saving failed. Previous settings are still active.', ...
          'Calibration cancelled. Tracking is paused.', ...
          'Head controller unavailable. Check Bluetooth and head power.', ...
          'Head settings timed out. Upload both updated ESP32 sketches.'};
        message=messages{row(4)+1};
        if row(4)==0 && row(3)==2, message='Axes and limits saved. Face forward and click Zero + track.'; end
        if row(4)==0 && row(5)==6, message='Full travel saved. Return to straight and click Zero + track.'; end
        set(ui.status,'string',message);
      end
      ui=enable_controls(ui);
    case 'tick'
      now=varargin{1}; fresh=varargin{2};
      if ui.fresh && ~fresh
        ui.configured=false;
        set(ui.status,'string','Waiting for fresh head data.');
      end
      ui.fresh=fresh;
      event='';
      if isappdata(ui.fig,'head-action')
        event=getappdata(ui.fig,'head-action'); rmappdata(ui.fig,'head-action');
      end
      if ui.writable && ~isempty(event) && (isempty(ui.pending) || strcmp(event,'cancel'))
        settings=ui.settings;
        operation=0;
        switch event
          case 'apply'
            settings(1)=get(ui.pan,'value')*(1-2*get(ui.panReverse,'value'));
            settings(2)=get(ui.tilt,'value')*(1-2*get(ui.tiltReverse,'value'));
            for k=1:4, settings(k+2)=round(100*str2double(get(ui.limit(k),'string'))); end
            if abs(settings(1))==abs(settings(2)) || any(~isfinite(settings)) || ...
                any(settings(3:6)<500 | settings(3:6)>36000)
              set(ui.status,'string','Choose different axes and limits from 5 to 360 degrees.');
            else
              operation=2;
            end
          case 'begin'
            operation=3;
            settings(1:2)=[0 0];
            if ~get(ui.auto,'value')
              settings(1:2)=[get(ui.pan,'value') get(ui.tilt,'value')];
            end
          case 'capture'
            if ui.step>=1 && ui.step<=5, operation=4; end
          case 'cancel'
            operation=5;
        end
        if operation>0
          ui=queue(ui,operation,settings,now);
          command=encode(ui.pending);
        end
      elseif ui.writable && fresh && ~ui.configured && isempty(ui.pending) && now-ui.lastQuery>10
        ui=queue(ui,1,ui.settings,now);
        ui.lastQuery=now;
        command=encode(ui.pending);
      elseif ~isempty(ui.pending) && now-ui.sent>3
        if ui.retries<2
          ui.retries=ui.retries+1; ui.sent=now;
          command=encode(ui.pending);
        else
          ui.pending=[];
          set(ui.status,'string','No settings reply. Upload both updated ESP32 sketches.');
        end
      end
      ui=enable_controls(ui);
    case 'close'
      if ui.writable && (ui.step>=1 && ui.step<=5 || ~isempty(ui.pending) && ismember(ui.pending(1),[3 4]))
        command=encode([5 mod(ui.sequence,4294967295)+1 0 ui.settings]);
      end
  end
end

function ui=queue(ui,operation,settings,now)
  ui.sequence=mod(ui.sequence,4294967295)+1;
  step=0; if operation==4, step=ui.step; end
  ui.pending=[operation ui.sequence step settings];
  ui.sent=now; ui.retries=0;
  set(ui.status,'string','Waiting for head controller confirmation...');
end

function command=encode(values)
  command=sprintf('@H,%d,%u,%d,%d,%d,%u,%u,%u,%u\n',values);
end

function reverse_limits(fields)
  first=get(fields(1),'string');
  set(fields(1),'string',get(fields(2),'string'));
  set(fields(2),'string',first);
end

function ui=show_settings(ui)
  set(ui.pan,'value',abs(ui.settings(1))); set(ui.tilt,'value',abs(ui.settings(2)));
  set(ui.panReverse,'value',ui.settings(1)<0); set(ui.tiltReverse,'value',ui.settings(2)<0);
  for k=1:4, set(ui.limit(k),'string',sprintf('%.2f',ui.settings(k+2)/100)); end
end

function ui=enable_controls(ui)
  ready=ui.writable && ui.fresh && ui.configured && isempty(ui.pending);
  active=ui.step>=1 && ui.step<=5;
  editing=ready && ~active;
  set([ui.pan ui.tilt ui.panReverse ui.tiltReverse ui.limit ui.apply ui.auto],'enable',onoff(editing));
  set(ui.begin,'enable',onoff(ready));
  set(ui.capture,'enable',onoff(ready && active));
  set(ui.cancel,'enable',onoff(ui.writable && (active || ~isempty(ui.pending) && ismember(ui.pending(1),[3 4]))));
  prompts={'Ready to calibrate','Look straight','Look left','Look right','Look up','Look down','Calibration complete'};
  set(ui.prompt,'string',prompts{ui.step+1});
  if active, set(ui.begin,'string','Restart calibration');
  else, set(ui.begin,'string','Calibrate head movement'); end
  if ~ui.writable
    set(ui.prompt,'string','Connect the receiver over USB to set up head tracking');
    set(ui.status,'string','Head settings are available in USB live mode.');
  elseif ~ui.fresh
    set(ui.prompt,'string','Waiting for live head data');
  elseif ~ui.configured
    set(ui.prompt,'string','Waiting for head settings');
  end
end

function value=onoff(enabled)
  value='off'; if enabled, value='on'; end
end

function h=label(parent,text,position)
  h=uicontrol('parent',parent,'style','text','string',text,'units','normalized', ...
    'position',position,'backgroundcolor','w','horizontalalignment','left','fontsize',10);
end

function h=button(parent,fig,text,event,position)
  h=uicontrol('parent',parent,'style','pushbutton','string',text,'units','normalized', ...
    'position',position,'backgroundcolor',[.92 .95 .97],'foregroundcolor',[.1 .15 .2], ...
    'callback',@(src,data) setappdata(fig,'head-action',event));
end
