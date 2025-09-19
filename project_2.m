A=[0 1 0; 245.11 -0.084 24.88;0 0 -250];
B=[0;0;5];
C=[1 0 0];
D=0;

c=0.3;
L=0.2;
R=50;
g=9.8;
M=0.475;
fv=0.04;

%% Q1 state feedback
co_inv=inv([0 0 124.4; 0 124.4 31110.4; 5 -1250 312500]);

poles_slow=[-60 -65 -70];
k_slow=place(A,B,poles_slow)

p_slow=inv(-C*inv(A-B*k_slow)*B)

poles_fast=[-100 -120 -150];
k_fast=place(A,B,poles_fast)

p_fast=inv(-C*inv(A-B*k_fast)*B)

%% Q3 Radyab ba control integral
A_bar=[0 1 0 0; 245.11 -0.084 24.88 0; 0 0 -250 0;-1 0 0 0];
B_bar=[0;0;5;0];
co_new=ctrb(A_bar,B_bar);
det_co_new=det(co_new)

poles_slow=[-60 -65 -70 -75];
k_slow_new=place(A_bar,B_bar,poles_slow);
k1_slow=k_slow_new(1,1:3)
k2_slow=k_slow_new(1,4)

poles_fast=[-100 -120 -150 -110];
k_fast_new=place(A_bar,B_bar,poles_fast);
k1_fast=k_fast_new(1,1:3)
k2_fast=k_fast_new(1,4)


%% Q4

A = [0 1 0; 245.11 -0.084 24.88; 0 0 -250];
C = [1 0 0];
desired_poles = [-100 -120 -150];
L_ob = place(A', C', desired_poles)'


%% Q5

% clc;
% clear;
% close all
% A = [-5 0;0 -7];
% B = [3;5];
% C = [B, A*B, A^2*B];
% rank_C = rank(C);
% n = size(A, 1);
% if rank_C == n
%     disp('The system is controllable.');
% else
%     disp('The system is not controllable.');
% end

F = [-5 0;0 -7];
A = [0 1 0; 245.11 -0.084 24.88; 0 0 -250];
L_ob2 = [1000;1500];
C = [1 0 0];

syms T11 T12 T13 T21 T22 T23
T = [T11 T12 T13 ; T21 T22 T23]; 
eq = T*A - F*T == L_ob2*C;
sol = solve(eq, [T11, T12, T13, T21, T22, T23]);
T_sol = [sol.T11 sol.T12 sol.T13; sol.T21 sol.T22 sol.T23];
disp('Matrix T is:');
disp(T_sol);
T=double(T_sol);
P = [C; T(1,:); T(2,:)];
p_inv=inv(P);
disp('Matrix P is:');
disp(P);

det_P = det(P);
disp('The determinant of matrix P is:');
disp(det_P);
inv_P=inv(P)


%% Q6

M=0.475;
L=0.2;
g=9.8;
R=50;
c=0.3;
fv=0.04;

% poles_fast=[-280 -290 -300 -285];
% k_fast_new=place(A_bar,B_bar,poles_fast);
% k1_fast=k_fast_new(1,1:3)
% k2_fast=k_fast_new(1,4)

