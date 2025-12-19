function [data, info] = control_signal
%control_signal gives an empty data for custom_pkg/control_signal
% Copyright 2019-2020 The MathWorks, Inc.
%#codegen
data = struct();
data.MessageType = 'custom_pkg/control_signal';
[data.Header, info.Header] = ros.internal.ros.messages.std_msgs.header;
info.Header.MLdataType = 'struct';
[data.Accel, info.Accel] = ros.internal.ros.messages.ros.default_type('single',1);
[data.Steer, info.Steer] = ros.internal.ros.messages.ros.default_type('single',1);
[data.Status, info.Status] = ros.internal.ros.messages.ros.default_type('int8',1);
info.MessageType = 'custom_pkg/control_signal';
info.constant = 0;
info.default = 0;
info.maxstrlen = NaN;
info.MaxLen = 1;
info.MinLen = 1;
info.MatPath = cell(1,9);
info.MatPath{1} = 'header';
info.MatPath{2} = 'header.seq';
info.MatPath{3} = 'header.stamp';
info.MatPath{4} = 'header.stamp.sec';
info.MatPath{5} = 'header.stamp.nsec';
info.MatPath{6} = 'header.frame_id';
info.MatPath{7} = 'accel';
info.MatPath{8} = 'steer';
info.MatPath{9} = 'status';
