function check_payload_gain
% Numerical payload sag estimate from the exported nominal LQR matrices.
% Requires Control System Toolbox (dlqr).
root=fileparts(fileparts(mfilename('fullpath')));
d=jsondecode(fileread(fullfile(root,'experiments','research_reference','standing_model_data.json')));
A=d.Ad_planted_wrench; B=d.Bd_planted_wrench;
Q=diag(repelem([0.02 0.05 0.2 0.5],3).^(-2));
R=diag(repelem([30 5],3).^(-2));
K=dlqr(A,B,Q,R);
weight=5*d.gravity;
fprintf('K(3,3) = %.4f N/m\n',K(3,3));
fprintf('K(3,9) = %.4f N s/m\n',K(3,9));
fprintf('One-axis nominal height sag estimate = %.3f mm\n',-1000*weight/K(3,3));
fprintf('K(5,5) = %.4f N m/rad\n',K(5,5));
fprintf('One-axis rear pitch estimate = %.3f deg\n',rad2deg(-0.15*weight/K(5,5)));
disp('Approximations neglect cross-axis terms, load-induced model changes, and constraints.');
end
