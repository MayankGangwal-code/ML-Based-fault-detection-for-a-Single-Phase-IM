function mp = sp_motor_params()
% Nameplate-style parameters of a 0.37 kW, 230 V, 50 Hz, 4-pole
% capacitor-run single-phase induction motor (main + auxiliary winding).
%   mp = [ rs   rr   Lls    Llr    Lm   ras  Llas   a    C      J     B     P  f ]
%         main  rotor main   rotor  mag  aux  aux   turns run   inert visc  poles Hz
%         res   res   leak   leak        res  leak  ratio cap
mp = [2.5  12   0.009  0.009  0.5  3.0  0.015  1.2  16e-6  0.01  0.001  4  50];
end
