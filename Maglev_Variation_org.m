function V = Maglev_Variation(student_ID)
%Maglev_Variation Personalisation of the maglev plant from a student ID.
%
%   V = Maglev_Variation(student_ID)
%
%   Used by Maglev_Dynamics (Tier 1) and Twin_Simulator (Tier 2), so the
%   same student ID gives the same plant in both. student_ID = 0 gives the
%   nominal plant (no variation, no disturbance).
%
%   Output struct V:
%       massFactor : ball mass multiplier            (about 0.95 .. 1.05)
%       RFactor    : coil resistance multiplier      (about 0.95 .. 1.05)
%       dOffset    : constant force on the ball [N], positive = downwards
%       dAmp       : amplitude of a sinusoidal force on the ball [N]
%       dFreq      : frequency of that force [rad/s]
%       noiseSeed  : seed of the sensor noise sequence
%
%   Digits used: d1 = last digit, d2 = tens, d3 = hundreds, d4 = thousands.

if nargin < 1, student_ID = 0; end
if ~isscalar(student_ID) || floor(student_ID) ~= student_ID
    error('student_ID must be an integer.');
end

mg = 8.42e-3*9.80665;                       % nominal ball weight [N]
V = struct('massFactor', 1, 'RFactor', 1, 'dOffset', 0, 'dAmp', 0, 'dFreq', 0, 'noiseSeed', 0);
if student_ID == 0, return; end

d1 = mod(student_ID, 10);
d2 = mod(floor(student_ID/10), 10);
d3 = mod(floor(student_ID/100), 10);
d4 = mod(floor(student_ID/1000), 10);

% Parameter uncertainty: +-5 %
V.massFactor = 1 + (d1 - 4.5)/90;
V.RFactor    = 1 + (d2 - 4.5)/90;

% Input disturbance: constant push (-5 % .. +5 % of the weight) plus a
% slow sinusoidal push (0 .. 4 % of the weight, 2 .. 10 rad/s)
V.dOffset = (mod(d3, 5) - 2)/2*0.05*mg;
V.dAmp    = mod(d4, 5)*0.01*mg;
V.dFreq   = 2 + 2*mod(d1 + d3, 5);

% Sensor noise sequence
V.noiseSeed = mod(student_ID, 2^31 - 1);
end
