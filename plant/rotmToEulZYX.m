function e = rotmToEulZYX(R)
%ROTMTOEULZYX  [roll pitch yaw] (rad) from body->world rotation matrix, Z-Y-X order.
e = [atan2(R(3,2), R(3,3)), -asin(max(min(R(3,1),1),-1)), atan2(R(2,1), R(1,1))];
end
