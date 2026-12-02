function test_head_viewer(keepFigures)
  if nargin<1, keepFigures=false; end
  graphics_toolkit('qt');
  addpath(fullfile(fileparts(mfilename('fullpath')),'..','octave'));
  f=figure('visible','off');
  [ui,~]=gimbal_head_controls('create',f,true);
  assert(strcmp(get(ui.prompt,'string'),'Waiting for live head data'));
  [ui,command]=gimbal_head_controls('tick',ui,0,true);
  assert(strcmp(get(ui.prompt,'string'),'Waiting for head settings'));
  assert(strncmp(command,'@H,1,',5));
  request=ui.pending(2);
  [ui,~]=gimbal_head_controls('reply',ui,[0 request 1 0 0 1 2 3000 4500 2000 3500],.1);
  assert(ui.configured && isempty(ui.pending));
  set(ui.pan,'value',2); setappdata(f,'head-action','apply');
  [ui,command]=gimbal_head_controls('tick',ui,.2,true);
  assert(isempty(command));
  set(ui.pan,'value',1);
  set(ui.panReverse,'value',1);
  callback=get(ui.panReverse,'callback'); callback(ui.panReverse,[]);
  assert(str2double(get(ui.limit(1),'string'))==45);
  setappdata(f,'head-action','apply');
  [ui,command]=gimbal_head_controls('tick',ui,.3,true);
  assert(ui.pending(4)==-1 && ui.pending(6)==4500);
  [ui,retry]=gimbal_head_controls('tick',ui,3.5,true);
  assert(strcmp(command,retry));
  request=ui.pending(2);
  [ui,~]=gimbal_head_controls('reply',ui,[0 request 2 0 0 -1 2 4500 3000 2000 3500],3.6);
  setappdata(f,'head-action','begin');
  [ui,command]=gimbal_head_controls('tick',ui,4,true);
  assert(ui.pending(1)==3 && all(ui.pending(4:5)==0));
  request=ui.pending(2);
  [ui,~]=gimbal_head_controls('reply',ui,[0 request 3 0 1 -1 2 4500 3000 2000 3500],4.1);
  prompts={'Look straight','Look left','Look right','Look up','Look down'};
  for step=1:5
    assert(strcmp(get(ui.prompt,'string'),prompts{step}));
    setappdata(f,'head-action','capture');
    [ui,command]=gimbal_head_controls('tick',ui,5+step,true);
    assert(ui.pending(1)==4 && ui.pending(3)==step);
    request=ui.pending(2);
    [ui,~]=gimbal_head_controls('reply',ui,[0 request 4 1 step -1 2 3000 4500 2000 3500],5.1+step);
    assert(~isempty(ui.pending));
    [ui,~]=gimbal_head_controls('reply',ui,[0 request 4 0 step+1 -1 2 3000 4500 2000 3500],5.8+step);
  end
  assert(ui.step==6 && isempty(ui.pending));
  assert(strcmp(get(ui.capture,'enable'),'off'));
  ui.step=3;
  [ui,~]=gimbal_head_controls('reply',ui,[0 ui.sequence 4 8 0 -1 2 3000 4500 2000 3500],20);
  assert(ui.step==0 && strcmp(get(ui.capture,'enable'),'off'));
  ui.step=3;
  close(f);
  [ui,command]=gimbal_head_controls('close',ui);
  assert(strncmp(command,'@H,5,',5));

  result=gimbal_live('demo',.6);
  assert(result.frames>0 && numel(result.figures)==2);
  assert(isempty(findall(result.figures(1),'tag','stick-dot')));
  if ~keepFigures, close(result.figures); end
  disp('Head viewer tests passed (axes, reverse, retries, five poses, close, demo).');
end
