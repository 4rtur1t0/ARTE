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
function direct_kinematics_symbolic_PRR
% link lengths

syms q1 q2 q3 A B C


% matrices DH
A01 = dh_sym(pi/2, q1, A, 0);
A12 = dh_sym(q2, B, 0, pi/2);
A23 = dh_sym(q3, C, 0, 0);

A02 = A01*A12;
A03 = A02*A23;

A03 = simplify(A03)
 
 




function A = dh_sym(theta, d, a, alpha)
syms q1 q2 q3 q4 q5 q6
% avoid almost zero elements in cos(alpha) and sin(alpha)
ca = cos(alpha);
sa = sin(alpha);
if abs(ca) < 1e-6
    ca = 0;
end
if abs(sa) < 1e-6
    sa = 0;
end
ct = cos(theta);
st = sin(theta);
if isnumeric(ct)
    if abs(ct) < 1e-6
        ct = 0;
    end
    if abs(st) < 1e-6
        st = 0;
    end
end


A=[ct  -ca*st   sa*st   a*ct;
   st   ca*ct  -sa*ct   a*st;
            0         sa             ca             d;
            0         0               0             1];
        

        
