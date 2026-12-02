function [rows,tail,sticks,head,servos] = gimbal_frames(tail, chunk)
  % USB reads can split or combine lines and include boot messages.
  data=[tail chunk]; rows=zeros(0,16); sticks=zeros(0,5); head=zeros(0,11); first=1;
  servos=zeros(0,12);
  for stop=reshape(find(data==char(10)),1,[])
    line=strtrim(data(first:stop-1)); first=stop+1;
    isStick=strncmp(line,'J1,',3);
    if strncmp(line,'SC1,',4)
      v=str2double(strsplit(line(5:end),',','CollapseDelimiters',false));
      if numel(v)==12 && isreal(v) && all(isfinite(v)) && all(v==fix(v)) && ...
          v(1)>=0 && v(2)>=1 && v(2)<=4294967295 && ismember(v(3),1:5) && ismember(v(4),0:3) && ...
          all(v(5:12)>=-90 & v(5:12)<=270) && v(5)<v(6) && v(6)<v(7) && v(8)<v(9) && v(9)<v(10)
        servos(end+1,:)=v;
      end
      continue;
    end
    if strncmp(line,'HC1,',4)
      values=str2double(strsplit(line(5:end),',','CollapseDelimiters',false));
      if numel(values)==11 && isreal(values) && all(isfinite(values)) && all(values==fix(values)) && ...
          values(1)>=0 && values(2)>=1 && values(2)<=4294967295 && ismember(values(3),1:5) && ...
          ismember(values(4),0:10) && ismember(values(5),0:6) && all(abs(values(6:7))<=3) && ...
          all(values(8:11)>=0 & values(8:11)<=36000)
        head(end+1,:)=values;
      end
      continue;
    end
    if ~isStick && ~strncmp(line,'G3,',3), continue; end
    fields=strsplit(line(4:end),',','CollapseDelimiters',false);
    values=str2double(fields);
    if ~isreal(values) || ~all(isfinite(values)), continue; end
    if isStick
      if numel(values)==5 && values(1)>=0 && all(values==fix(values)) && ...
          ismember(values(2),[0 1]) && all(abs(values(3:4))<=100) && ismember(values(5),0:3)
        sticks(end+1,:)=values;
      end
    elseif numel(values)==16 && all(values(2:3)>=-90 & values(2:3)<=270) ...
         && any(values(6)==[0 1 2 4]) && all(ismember(values(7:9),[0 1]))
      rows(end+1,:)=values;
    end
  end
  tail=data(first:end);
  if numel(tail)>512, tail=''; end
end

%!test
%! [a,s]=gimbal_frames('',sprintf('boot\nG3,50,90,-90,1500'));
%! assert(isempty(a)); [b,s]=gimbal_frames(s,sprintf(',500,1,1,1,1,48,3,4,5,0,0,9.8\r\nbad\n'));
%! assert(isempty(s)); assert(b(2:3),[90 -90]); assert(b(11:13),[3 4 5]);

%!test
%! [g,t,j]=gimbal_frames('',sprintf('G3,50,90,90,1500,1500,0,1,0,0,0,0,0,0,0,0,0\nJ1,50,1,-34'));
%! [~,t,j2]=gimbal_frames(t,sprintf(',87,3\r\nJ1,100,0,-34,87,3\nJ1,150,1,110,0,0\n'));
%! assert(size(g,1),1); assert(isempty(j)); assert(isempty(t));
%! assert(j2,[50 1 -34 87 3;100 0 -34 87 3]);

%!test
%! [g,t,j,h]=gimbal_frames('',sprintf('HC1,10,42,4,1,5,-1,2,3000,'));
%! assert(isempty(h));
%! [g,t,j,h]=gimbal_frames(t,sprintf('4500,2000,3500\nHC1,11,42,4,0,6,-1,2,3000,4500,2000,3500\n'));
%! assert(h(:,2),[42;42]); assert(h(:,4:5),[1 5;0 6]); assert(isempty(t));
%! [g,t,j,h]=gimbal_frames('',sprintf('HC1,10,42,4,99,5,-1,2,3000,4500,2000,3500\n'));
%! assert(isempty(h));
