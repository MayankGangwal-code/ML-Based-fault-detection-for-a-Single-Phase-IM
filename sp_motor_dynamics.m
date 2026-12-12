function [dx, y] = sp_motor_dynamics(x, u, p)
% Single-phase capacitor-run induction motor, stationary (q-d) reference frame.
% Shared by the Simulink Level-2 S-function AND the fast ODE solver so that
% both always use exactly the same equations.
%
%  States  x = [ lam_qs; lam_ds; lam_qr; lam_dr; wm; vc ]
%            main-winding flux, aux-winding flux, rotor q/d flux,
%            mechanical speed [rad/s], capacitor voltage [V]
%  Inputs  u = [ vs ; TL0 ]   supply voltage [V], load torque at sync. speed [N.m]
%  Outputs y = [ i_main; i_aux; i_line; speed_rpm; Te; vc ]
%  Params  p = sp_motor_params() vector

rs=p(1); rr=p(2); Lls=p(3); Llr=p(4); Lm=p(5); ras=p(6); Llas=p(7);
a=p(8);  C=p(9);  J=p(10); B=p(11);  P=p(12); f=p(13);

lqs=x(1); lds=x(2); lqr=x(3); ldr=x(4); wm=x(5); vc=x(6);

% --- currents from fluxes (2x2 inverse, q-axis and d-axis) ---------------
Aq = Lls+Lm;      Bq = Lm;     Dq = Llr+Lm;   detq = Aq*Dq - Bq^2;
iqs = ( Dq*lqs - Bq*lqr)/detq;
iqr = (-Bq*lqs + Aq*lqr)/detq;

Ad = Llas+a^2*Lm; Bd = a*Lm;   Dd = Llr+Lm;   detd = Ad*Dd - Bd^2;
ids = ( Dd*lds - Bd*ldr)/detd;
idr = (-Bd*lds + Ad*ldr)/detd;

% --- electrical + mechanical equations -----------------------------------
vs  = u(1);   TL0 = u(2);
wr  = (P/2)*wm;                       % electrical rotor speed
wsm = 2*pi*f/(P/2);                   % synchronous mechanical speed
Te  = (P/2)*(lqr*idr - ldr*iqr);      % electromagnetic torque
TL  = TL0*(wm/wsm)*abs(wm/wsm);       % fan / blower type load

dx = [ vs - rs*iqs;                   % main winding  (supply direct)
       vs - vc - ras*ids;             % aux winding   (in series with capacitor)
      -rr*iqr + wr*ldr;
      -rr*idr - wr*lqr;
       (Te - TL - B*wm)/J;
       ids/C ];

y  = [iqs; ids; iqs+ids; wm*60/(2*pi); Te; vc];
end
