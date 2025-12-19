function [data, info] = encoder_estimate
%encoder_estimate gives an empty data for custom_pkg/encoder_estimate
% Copyright 2019-2020 The MathWorks, Inc.
%#codegen
data = struct();
data.MessageType = 'custom_pkg/encoder_estimate';
[data.Velocity, info.Velocity] = ros.internal.ros.messages.ros.default_type('single',1);
[data.Acceleration, info.Acceleration] = ros.internal.ros.messages.ros.default_type('single',1);
info.MessageType = 'custom_pkg/encoder_estimate';
info.constant = 0;
info.default = 0;
info.maxstrlen = NaN;
info.MaxLen = 1;
info.MinLen = 1;
info.MatPath = cell(1,2);
info.MatPath{1} = 'velocity';
info.MatPath{2} = 'acceleration';
