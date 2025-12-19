function yaw_natnet = make_yaw(quaternion,qRot)
    q = mtimes(quaternion,qRot);
    a = EulerAngles(q, 'zyx');
    yaw_natnet = -a(3);
end

