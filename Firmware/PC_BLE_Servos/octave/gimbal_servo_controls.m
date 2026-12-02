function [ui,command]=gimbal_servo_controls(action,ui,varargin)
  command='';
  switch action
    case 'create'
      fig=ui; writable=varargin{1};
      panel=uipanel('parent',fig,'title','Manual servos and travel limits','units','normalized', ...
                    'position',[.64 .16 .35 .78],'backgroundcolor','w');
      ui=struct('fig',fig,'panel',panel,'writable',writable,'configured',false, ...
        'fresh',false,'busy',false,'pending',[],'sequence',randi(1000000000), ...
        'sent',0,'retries',0,'lastQuery',-Inf,'settings',[0 90 180 -90 90 270]);
      label(panel,'Jog pauses head tracking. Edit limits, then Save.',[.04 .90 .92 .065]);
      label(panel,'Jog step (degrees)',[.04 .82 .48 .06]);
      ui.step=uicontrol(panel,'style','popupmenu','string',{'1','5','10'},'value',2, ...
        'units','normalized','position',[.57 .83 .39 .055],'backgroundcolor','w','foregroundcolor',[.1 .15 .2]);
      ui.jog(1)=button(panel,fig,'Pan -5','pan-', [.04 .73 .28 .07]);
      ui.pan=label(panel,'Pan: --',[.34 .73 .30 .07]);
      ui.jog(2)=button(panel,fig,'Pan +5','pan+', [.66 .73 .30 .07]);
      ui.jog(3)=button(panel,fig,'Tilt -5','tilt-', [.04 .63 .28 .07]);
      ui.tilt=label(panel,'Tilt: --',[.34 .63 .30 .07]);
      ui.jog(4)=button(panel,fig,'Tilt +5','tilt+', [.66 .63 .30 .07]);
      ui.center=button(panel,fig,'Move both to saved center','center',[.04 .53 .92 .07]);
      label(panel,'Saved servo travel (degrees)',[.04 .435 .92 .055]);
      names={'Minimum','Center','Maximum'};
      for k=1:3, label(panel,names{k},[.20+.26*(k-1) .37 .24 .05]); end
      label(panel,'Pan',[.04 .29 .14 .05]); label(panel,'Tilt',[.04 .21 .14 .05]);
      for k=1:6
        ui.limit(k)=uicontrol(panel,'style','edit','string',num2str(ui.settings(k)), ...
          'units','normalized','position',[.20+.26*mod(k-1,3) .29-.08*floor((k-1)/3) .24 .06], ...
          'backgroundcolor','w','foregroundcolor',[.1 .15 .2]);
      end
      ui.endpoint=uicontrol(panel,'style','popupmenu','string', ...
        {'Pan minimum','Pan center','Pan maximum','Tilt minimum','Tilt center','Tilt maximum'}, ...
        'value',3,'units','normalized','position',[.04 .12 .48 .06], ...
        'backgroundcolor','w','foregroundcolor',[.1 .15 .2]);
      ui.adjust(1)=button(panel,fig,'-5','limit-', [.55 .12 .18 .06]);
      ui.adjust(2)=button(panel,fig,'+5','limit+', [.77 .12 .19 .06]);
      ui.save=button(panel,fig,'Save travel limits','save',[.04 .025 .92 .07]);
      ui.status=label(fig,'Waiting for receiver settings',[.65 .025 .33 .12]);
      ui=enable(ui);
    case 'reply'
      rows=varargin{1};
      for k=1:size(rows,1)
        row=rows(k,:);
        if isempty(ui.pending) || row(2)~=ui.pending(2), continue; end
        ui.pending=[];
        ui.configured=true;
        ui.settings=row(5:10);
        if row(4)==0
          if row(3)<=2
            for j=1:6, set(ui.limit(j),'string',num2str(ui.settings(j))); end
          end
          if row(3)==1, message='Ready. Jog manually or edit and save travel limits.';
          elseif row(3)==2, message='Travel limits saved on the receiver. Head tracking paused.';
          else, message=sprintf('Manual target: pan %d, tilt %d. Zero + track resumes head control.',row(11:12)); end
        else
          messages={'Invalid limits. Use -90 <= minimum < center < maximum <= 270.', ...
                    'Saving failed. Previous limits remain active.', ...
                    'Finish or cancel head calibration before moving manually.'};
          message=messages{row(4)};
        end
        set(ui.status,'string',message);
      end
      ui=enable(ui);
    case 'tick'
      now=varargin{1}; last=varargin{2}; fresh=varargin{3}; ui.busy=varargin{4};
      if ui.fresh && ~fresh
        ui.configured=false; set(ui.status,'string','Waiting for fresh receiver data.');
      end
      ui.fresh=fresh;
      if ~isempty(last)
        set(ui.pan,'string',sprintf('Pan: %.0f',last(2)));
        set(ui.tilt,'string',sprintf('Tilt: %.0f',last(3)));
      end
      steps=[1 5 10]; step=steps(get(ui.step,'value'));
      captions={sprintf('Pan -%d',step),sprintf('Pan +%d',step),sprintf('Tilt -%d',step),sprintf('Tilt +%d',step)};
      for k=1:4, set(ui.jog(k),'string',captions{k}); end
      set(ui.adjust(1),'string',sprintf('-%d',step)); set(ui.adjust(2),'string',sprintf('+%d',step));
      event='';
      if isappdata(ui.fig,'servo-action')
        event=getappdata(ui.fig,'servo-action'); rmappdata(ui.fig,'servo-action');
      end
      ready=ui.writable && fresh && ui.configured && isempty(ui.pending) && ~ui.busy;
      if ready && ~isempty(event)
        values=zeros(1,6); operation=0;
        switch event
          case {'pan-','pan+','tilt-','tilt+'}
            operation=3; values(1)=1+strncmp(event,'tilt',4);
            values(2)=step*(2*(event(end)=='+')-1);
          case 'center'
            operation=4;
          case {'limit-','limit+'}
            index=get(ui.endpoint,'value'); value=str2double(get(ui.limit(index),'string'));
            if isfinite(value)
              value=max(-90,min(270,round(value)+step*(2*(event(end)=='+')-1)));
              set(ui.limit(index),'string',num2str(value));
              set(ui.status,'string','Limit edited. Click Save travel limits to apply it.');
            end
          case 'save'
            for j=1:6, values(j)=str2double(get(ui.limit(j),'string')); end
            if valid_limits(values), operation=2;
            else, set(ui.status,'string','Use whole degrees: -90 <= minimum < center < maximum <= 270.'); end
        end
        if operation>0, ui=queue(ui,operation,values,now); command=encode(ui.pending); end
      elseif ui.writable && fresh && ~ui.configured && isempty(ui.pending) && now-ui.lastQuery>10
        ui=queue(ui,1,zeros(1,6),now); ui.lastQuery=now; command=encode(ui.pending);
      elseif ~isempty(ui.pending) && now-ui.sent>2
        if ui.retries<2
          ui.retries=ui.retries+1; ui.sent=now; command=encode(ui.pending);
        else
          ui.pending=[]; set(ui.status,'string','No servo reply. Upload the updated gimbal receiver sketch.');
        end
      end
      ui=enable(ui);
  end
end

function valid=valid_limits(v)
  valid=all(isfinite(v)) && all(v==round(v)) && all(v>=-90 & v<=270) && ...
    v(1)<v(2) && v(2)<v(3) && v(4)<v(5) && v(5)<v(6);
end
function ui=queue(ui,operation,values,now)
  ui.sequence=mod(ui.sequence,4294967295)+1;
  ui.pending=[operation ui.sequence values]; ui.sent=now; ui.retries=0;
  set(ui.status,'string','Waiting for receiver confirmation...');
end
function command=encode(v)
  command=sprintf('@S,%d,%u,%d,%d,%d,%d,%d,%d\n',v);
end
function ui=enable(ui)
  ready=ui.writable && ui.fresh && ui.configured && isempty(ui.pending) && ~ui.busy;
  state='off'; if ready, state='on'; end
  set([ui.step ui.jog ui.center ui.limit ui.endpoint ui.adjust ui.save],'enable',state);
  if ~ui.writable, set(ui.status,'string','Connect the receiver over USB for manual control.'); end
end
function h=label(parent,text,position)
  h=uicontrol('parent',parent,'style','text','string',text,'units','normalized', ...
    'position',position,'backgroundcolor','w','foregroundcolor',[.1 .15 .2], ...
    'horizontalalignment','left','fontsize',10);
end
function h=button(parent,fig,text,event,position)
  h=uicontrol('parent',parent,'style','pushbutton','string',text,'units','normalized', ...
    'position',position,'backgroundcolor',[.92 .95 .97],'foregroundcolor',[.1 .15 .2], ...
    'callback',@(src,data) setappdata(fig,'servo-action',event));
end
