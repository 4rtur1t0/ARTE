% Copyright (C) 2016, by Arturo Gil Aparicio
%
% This file is part of ARTE (A Robotics Toolbox for Education).
% 
% ARTE is free software: you can redistribute it and/or modify
% it under the terms of the GNU Lesser General Public License as published by
% the Free Software Foundation, either version 3 of the License, or
% (at your option) any later version.
% 
% ARTE is distributed in the hope that it will be useful,
% but WITHOUT ANY WARRANTY; without even the implied warranty of
% MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
% GNU Lesser General Public License for more details.
% 
% You should have received a copy of the GNU Leser General Public License
% along with ARTE.  If not, see <http://www.gnu.org/licenses/>.
function jacobian_determinant_symbolic
syms q1 q2 L2 L3

J = [-L2*sin(q1)-L3*sin(q1+q2) -L3*sin(q1+q2) 0 0; 
     L2*cos(q1)+L3*cos(q1+q2)   L3*cos(q1+q2) 0 0;
      0  0  -1  0;
      1  1   0 -1];

dvw = det(J);
dvw = simplify(dvw)

Jv = J(1:3, 1:3);

dv = det(Jv);
dv = simplify(dv)

