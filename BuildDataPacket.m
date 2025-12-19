
%% build shared memory manager

csc_path = 'C:\Windows\Microsoft.NET\Framework\v4.0.30319\';
%csc_path = 'C:\Users\h_kok\ParkingSimulationori';
csc_exe = 'csc.exe';
target_cs = [cd '\' 'SharedMemoryForMatlab.cs'];
% target_cs = [cd '\' 'SharedMemoryManager.cs'];
 target_cs2 = [cd '\' 'DataPacket.cs'];
% target_cs2 = [cd '\' 'Class2.cs'];
%target_cs3 = [cd '\' 'ICarComm.cs'];

% library build by csc
command = [csc_path csc_exe ' -target:library ' target_cs];
disp(command);
% run csc to compile!
ret = system( command );
% 
command2 = [csc_path csc_exe ' -target:library /r:' cd '\SharedMemoryForMatlab.dll ' target_cs2];

% command2 = [csc_path csc_exe ' -target:library /r:' cd '\SharedMemoryManager.dll ' target_cs2];
disp(command2);
%run csc to compile!
ret = system( command2 );

%command3 = [csc_path csc_exe ' -target:library /r:' cd '\ICarComm.dll' target_cs3];
%disp(command3);
% run csc to compile!
%ret = system( command3 );


% 
% %% build COMS data packet
% 
% csc_path = 'C:\Windows\Microsoft.NET\Framework\v4.0.30319\';
% csc_exe = 'csc.exe';
% target_cs = [cd '\' 'comscom_nu.cs'];
% 
% % library build by csc
% command = [csc_path csc_exe ' -unsafe -target:library ' target_cs];
% 
% % run csc to compile!
% ret = system( command );