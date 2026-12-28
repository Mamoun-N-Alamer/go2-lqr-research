function sys = standing_model(inputs, legs)
%STANDING_MODEL Linear model of the Go2 standing on four fixed feet.
%   UNTESTED: written without access to MATLAB. Mirrors models/standing_model.py.
%
%   sys = standing_model()                    feet-fixed legs, wrench inputs
%   sys = standing_model('forces', 'rigid')   any other combination
%
%   inputs: 'wrench' (6: force and moment at the CoM point) or
%           'forces' (12: foot forces FR, FL, RR, RL)
%   legs:   'planted' (legs move with fixed feet) or 'rigid' (legs frozen)
%
%   State (12): position, roll/pitch/yaw, linear velocity, angular velocity.
%   Output (30): IMU angles, gyro, 12 joint angles, 12 joint velocities.
%   Returns A, B, C, D (continuous), Ad, Bd (zero-order hold) and dt. SI units.
%   Data: standing_model_data.json, written by python -m models.export_matlab.
%   No toolbox is required. The result is checked against the Python matrices.

if nargin < 1, inputs = 'wrench'; end
if nargin < 2, legs = 'planted'; end

folder = fileparts(mfilename('fullpath'));
data = jsondecode(fileread(fullfile(folder, 'standing_model_data.json')));

% Inertia at the CoM point, and the map from body pose to true CoM motion.
switch legs
    case 'planted'
        M = data.planted_inertia;
        S = data.planted_com_map;
    case 'rigid'
        M = blkdiag(data.mass * eye(3), data.rigid_inertia);
        S = eye(3, 6);
    otherwise
        error('unknown leg model: %s', legs);
end

switch inputs
    case 'forces'
        % Fixed forces at fixed feet: the lever arm is the full CoM shift.
        H = repmat(eye(3), 1, 4);
        moments = zeros(3, 12);
        for k = 1:4
            moments(:, 3*k-2:3*k) = skew(data.feet(k, :));
        end
        H = [H; moments];
        lever = S;
    case 'wrench'
        % The wrench moves with the body: only the relative CoM shift remains.
        H = eye(6);
        lever = S - eye(3, 6);
    otherwise
        error('unknown inputs: %s', inputs);
end

K = [zeros(3, 6); skew([0, 0, data.mass * data.gravity]) * lever];
nu = size(H, 2);

sys.A = [zeros(6), eye(6); M \ K, zeros(6)];
sys.B = [zeros(6, nu); M \ H];
sys.C = zeros(30, 12);
sys.C(1:3, 4:6) = eye(3);
sys.C(4:6, 10:12) = eye(3);
sys.C(7:18, 1:6) = data.joint_map;
sys.C(19:30, 7:12) = data.joint_map;
sys.D = zeros(30, nu);

sys.dt = data.sample_time;
Phi = expm([sys.A, sys.B; zeros(nu, 12 + nu)] * sys.dt);
sys.Ad = Phi(1:12, 1:12);
sys.Bd = Phi(1:12, 13:end);

for name = {'A', 'B', 'Ad', 'Bd'}
    expected = data.([name{1}, '_', legs, '_', inputs]);
    difference = max(max(abs(sys.(name{1}) - expected)));
    assert(difference < 1e-8, '%s differs from Python by %g', name{1}, difference);
end
end

function X = skew(r)
% skew(r) * f equals cross(r, f)
X = [0, -r(3), r(2); r(3), 0, -r(1); -r(2), r(1), 0];
end
