function [pan_rotation, camera_rotation, forward] = gimbal_pose(pan, tilt, calibration)
  % [pan forward command, tilt forward command, pan scale, tilt scale].
  % World axes: +X forward, +Y left, +Z up. Positive elevation points up.
  if nargin < 3, calibration = [90 90 1 1]; end
  a = (pan - calibration(1)) * calibration(3);
  b = (tilt - calibration(2)) * calibration(4);
  pan_rotation = [cosd(a) -sind(a) 0; sind(a) cosd(a) 0; 0 0 1];
  tilt_rotation = [cosd(b) 0 -sind(b); 0 1 0; sind(b) 0 cosd(b)];
  camera_rotation = pan_rotation * tilt_rotation;
  forward = camera_rotation(:,1);
end

%!assert (gimbal_pose(90,90), eye(3), 1e-10)
%!test
%! cases = [90 90 1 0 0; 180 90 0 1 0; 180 135 0 sqrt(.5) sqrt(.5); 90 180 0 0 1; 90 270 -1 0 0; 90 -90 -1 0 0];
%! for c=cases'
%!   [~, r, f] = gimbal_pose(c(1), c(2));
%!   assert(f, c(3:5), 1e-10); assert(r'*r, eye(3), 1e-10);
%! end
