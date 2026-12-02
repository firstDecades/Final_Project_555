function mpc = mpc_setup(P)
%MPC_SETUP  Builds the parts of the MPC that never change.
%
% Prediction model: the same thing the inner computed-torque loop promises,
% q_ddot = u (+ disturbance estimate d_hat). Per joint that is a double
% integrator, discretized exactly with step dtp:
%   x = [q; qd] (6x1)
%   x_{k+1} = Ad x_k + Bd (u_k + d_hat)
%   Ad = [I  dtp I; 0  I],   Bd = [dtp^2/2 I; dtp I]
%
% "Condensing": stack every predicted state as a function of x0 and the
% whole input sequence U = [u_0; ...; u_{N-1}] (3N x 1):
%   X = Sx x0 + Su U,   with  x_k = Ad^k x0 + sum_{j=1..k} Ad^(k-j) Bd u_{j-1}
% Then the optimizer only searches over U (3N numbers), and the states
% follow automatically.

N = P.mpc.N;
dt = P.mpc.dtp;
Ad = [eye(3), dt*eye(3); zeros(3), eye(3)];
Bd = [0.5*dt^2*eye(3); dt*eye(3)];

Sx = zeros(6*N, 6);
Su = zeros(6*N, 3*N);
for k = 1:N
    rows = 6*(k-1) + (1:6);
    Sx(rows,:) = Ad^k;
    for j = 1:k
        Su(rows, 3*(j-1) + (1:3)) = Ad^(k-j)*Bd;
    end
end

iq = zeros(3*N,1);     % rows of X that are joint positions
for k = 1:N
    iq(3*(k-1) + (1:3)) = 6*(k-1) + (1:3);
end
iv = iq + 3;           % rows of X that are joint velocities

mpc.Sxq = Sx(iq,:);  mpc.Suq = Su(iq,:);
mpc.Sxv = Sx(iv,:);  mpc.Suv = Su(iv,:);
mpc.U_prev  = zeros(3*N, 1);   % last optimal plan (warm start + linearization)
mpc.d_hat   = zeros(3, 1);     % disturbance estimate [rad/s^2]
mpc.qd_prev = [];
mpc.u_prev  = zeros(3, 1);
end
