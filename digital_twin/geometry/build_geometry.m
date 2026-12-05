function parts = build_geometry(outDir)
%BUILD_GEOMETRY  Generate detailed CAD meshes (STL, millimetres) of every
%   component of the Maglev Teaching Demonstrator and a parts manifest used
%   by the Simscape Multibody model.
%
%   Static parts are written in WORLD coordinates (origin at the centre of
%   the top face of the base plate, +Z up) so they attach directly to the
%   World frame. The start-support rod (M09) is written in its own body
%   frame (origin = cup frame) because it moves on a prismatic joint.
%
%   Part IDs in the manifest follow the hardware & sourcing list (E01..E14,
%   M01..M13). Everything is dimensioned from the list or from the
%   manufacturers' published outlines; see docs/DigitalTwin_Guide.md.

if nargin < 1, outDir = fullfile(fileparts(mfilename('fullpath')),'stl'); end
if ~exist(outDir,'dir'), mkdir(outDir); end
warning('off','MATLAB:polyshape:repairedBySimplify');
warning('off','MATLAB:polyshape:boolOperationFailed');
P = maglev_params(); G = P.geom;
ax = [G.axisX G.axisY];
MAT = materials();
parts = struct('name',{},'file',{},'mat',{},'matName',{},'body',{},'id',{},'desc',{});

    function add(name, mesh, matName, id, desc, body)
        if nargin < 6, body = 'world'; end
        ff = fullfile(outDir, [name '.stl']);
        gm.writestl(mesh, ff);
        kk = numel(parts)+1;
        parts(kk).name = name; parts(kk).file = ff; parts(kk).mat = MAT.(matName); parts(kk).matName = matName;
        parts(kk).body = body; parts(kk).id = id; parts(kk).desc = desc;
        fprintf('  %-28s %7d tris  (%s)\n', name, size(mesh.F,1), id);
    end

fprintf('Building maglev CAD geometry in %s\n', outDir);

%% ======================= Lab bench (context) ==========================
bench = gm.extrude(gm.rrect(0, 20, 1000, 700, 6, 6), G.benchZ-30, G.benchZ);
add('bench_top', bench, 'laminate', '-', 'Laboratory bench top (context only)');

%% ======================= M01 base plate ===============================
L = G.plate(1); W = G.plate(2); t = G.plate(3);
holes = {};
feet = [135 110; -135 110; 135 -110; -135 -110];
for k=1:4, holes{end+1} = gm.circ(feet(k,1), feet(k,2), 2.75, 24); end %#ok<AGROW>
brkX = [-68.5 -111.5 68.5 111.5];
for k=1:4, holes{end+1} = gm.circ(brkX(k), G.vslotY, 2.75, 24); end %#ok<AGROW>
for a = [90 210 330], holes{end+1} = gm.circ(ax(1)+37*cosd(a), ax(2)+37*sind(a), 2.25, 20); end %#ok<AGROW>
base = chamfered_plate(@(ins) gm.rrect(0,0,L-2*ins,W-2*ins,12-ins,10), holes, -t, 0, 0.8);
add('M01_base_plate', base, 'al_blast', 'M01', 'Aluminium base plate 300 x 250 x 6 mm');

% rubber bumper feet
ft = {};
for k=1:4
    prof = [0 -t; 9 -t; 10 -t-1; 10 -t-8; 9.2 -t-10.6; 7 -t-11.8; 0 -t-12];
    ft{end+1} = gm.xf(gm.revolve(prof, 40), eye(3), [feet(k,:) 0]); %#ok<AGROW>
end
add('base_feet', gm.merge(ft), 'rubber', 'M12', 'Rubber bumper feet (4x)');

%% ======================= M02 / M03 V-slot extrusions ==================
vs = vslot_profile();
vert = {};
for x = G.vslotX
    vert{end+1} = gm.xf(gm.extrude(vs, 0, G.vslotLen), eye(3), [x G.vslotY 0]); %#ok<AGROW>
end
% cross member along X: profile in (Y,Z) plane
crossM = gm.extrude(vs, -G.crossLen/2, G.crossLen/2);       % along local z
Rx = [0 0 1; 1 0 0; 0 1 0];                                % local z -> X, x -> Y, y -> Z
crossM = gm.xf(crossM, Rx, [0 G.vslotY G.crossZ+10]);
add('M02_vertical_extrusions', gm.merge(vert), 'al_anod', 'M02', '20 x 20 V-slot, 250 mm (2x)');
add('M03_cross_member', crossM, 'al_anod', 'M03', '20 x 20 V-slot, 200 mm');

% end caps on the cross member and the tops are covered by it
ec = {};
for s = [-1 1]
    cap = gm.extrude(gm.rrect(0,0,20,20,1.5,4), 0, 2);
    rib = gm.extrude(gm.rrect(0,0,5,5,1,3), -4, 0);
    c = gm.merge(cap, rib);
    if s < 0, c = gm.xf(c, gm.rot('y',180)); end
    ec{end+1} = gm.xf(gm.xf(c, Rx), eye(3), [s*G.crossLen/2 G.vslotY G.crossZ+10]); %#ok<AGROW>
end
add('extrusion_end_caps', gm.merge(ec), 'nylon_black', 'M12', 'Black end caps for 20 x 20 extrusion');

%% ======================= corner brackets + screws ======================
% local bracket: corner at origin, leg A along +u on w=0 (thick +w),
% leg B along +w on u=0 (thick +u), width along v.
brk = corner_bracket();
B = {};   S = {};
fr = @(u,w) [u(:) cross3(w,u) w(:)];
    function c = cross3(w,u), c = cross(w(:),u(:)); end
frames = { ...
  fr([1 0 0],[0 0 1]),  [-80 20 0];   fr([-1 0 0],[0 0 1]), [-100 20 0]; ...
  fr([-1 0 0],[0 0 1]), [80 20 0];    fr([1 0 0],[0 0 1]),  [100 20 0]; ...
  fr([1 0 0],[0 0 -1]), [-80 20 250]; fr([-1 0 0],[0 0 -1]), [80 20 250]};
for z = [G.plateLoZ(1) G.plateHiZ(1)]
    for x = G.vslotX
        frames(end+1,:) = {fr([0 -1 0],[0 0 -1]), [x 10 z]}; %#ok<AGROW>
    end
end
btn = button_head(9.5, 2.75, 3);
for k = 1:size(frames,1)
    Rk = frames{k,1}; Tk = frames{k,2};
    B{end+1} = gm.xf(brk, Rk, Tk); %#ok<AGROW>
    % screw on leg A (head on +w side) and leg B (head on +u side)
    sA = gm.xf(btn, eye(3), [11.5 0 3]);
    sB = gm.xf(btn, [0 0 1; 0 1 0; -1 0 0], [3 0 11.5]);   % z -> +u
    if k >= 7   % plate brackets: leg A screw goes up through the acrylic plate
        sA = gm.xf(btn, diag([1 -1 -1]), [11.5 0 -6]);     % head on top of plate (local -w)
    end
    S{end+1} = gm.xf(gm.merge(sA, sB), Rk, Tk); %#ok<AGROW>
end
add('corner_brackets', gm.merge(B), 'al_cast', 'M12', 'Cast 2020 corner brackets (10x)');

%% ======================= M06 retaining plates ==========================
pl = {}; orings = {};
for zz = {G.plateLoZ, G.plateHiZ}
    z = zz{1};
    outer = unique_rows_keep(rrect_front(-100,100,-80,10,8));
    b = gm.circ(ax(1), ax(2), 28.8, 96);
    h1 = gm.circ(-90,-1.5,2.75,20); h2 = gm.circ(90,-1.5,2.75,20);
    ps = polyshape({outer(:,1), b(:,1), h1(:,1), h2(:,1)}, {outer(:,2), b(:,2), h1(:,2), h2(:,2)});
    pl{end+1} = gm.extrude(ps, z(1), z(2)); %#ok<AGROW>
    orings{end+1} = gm.xf(gm.torus(G.tubeRo+1.2, 1.2, 96, 16), eye(3), [ax z(2)+1.2]); %#ok<AGROW>
end
add('M06_retaining_plates', gm.merge(pl), 'acrylic', 'M06', 'Laser-cut 6 mm cast acrylic tube retaining plates (2x)');
add('M06_tube_orings', gm.merge(orings), 'rubber', 'M06', 'Nitrile O-rings locating the tube');

%% ======================= M04 coil hanger + coil E02 ====================
hz = G.bracketZ;
slot1 = gm.rrect(-25, 20, 5.5, 13.5, 2.749, 8); slot2 = gm.rrect(25, 20, 5.5, 13.5, 2.749, 8);
hc = gm.circ(ax(1), ax(2), 4.25, 32);
cn1 = gm.circ(28-6, -15, 1.6, 16); cn2 = gm.circ(28+6, -15, 1.6, 16);
hanger = chamfered_plate(@(ins) gm.rrect(0, -22.5, 80-2*ins, 105-2*ins, 6-ins, 8), ...
    {slot1, slot2, hc, cn1, cn2}, hz(1), hz(2), 0.6);
add('M04_coil_hanger', hanger, 'al_blast', 'M04', 'Aluminium coil hanger plate, slotted for alignment');
hs = {gm.xf(btn, eye(3), [-25 18 hz(2)]), gm.xf(btn, eye(3), [25 22 hz(2)])};
% M8 washer + nut on the core stud
hs{end+1} = gm.xf(gm.cyl(8.0, 0, 1.6, 48, 4.3), eye(3), [ax hz(2)]);
hs{end+1} = gm.xf(gm.hexnut(13, 6.5, 8), gm.rot('z',12), [ax hz(2)+1.6]);
S = [S hs];

% soft-iron core with M8 stud (machined, single piece)
coreP = [0 G.poleZ; G.coreR-0.5 G.poleZ; G.coreR G.poleZ+0.5; G.coreR G.spacerZ(2); 4.2 G.spacerZ(2); 0 G.spacerZ(2)];
core = gm.revolve(coreP, 96);
thr = @(th,z) min(3.46 + 0.62*tri(mod((z - 1.25*th/(2*pi))/1.25,1)), 4.0 - max(0, z-(G.spacerZ(2)+20.6)));
stud = gm.radial(thr, G.spacerZ(2), G.spacerZ(2)+22, 64, 150);
add('E02_core', gm.merge(core, stud), 'iron', 'E02', 'Low-carbon steel core, 19 mm, M8 stud');
spacer = gm.xf(gm.cyl(15, G.spacerZ(1), G.spacerZ(2), 64, 9.6), eye(3), [ax 0]);
% bobbin
bp = [9.6 G.bobBotFl(1); G.flangeR-0.5 G.bobBotFl(1); G.flangeR G.bobBotFl(1)+0.5; G.flangeR G.bobBotFl(2)-0.5; ...
      G.flangeR-0.5 G.bobBotFl(2); G.windRi G.bobBotFl(2); G.windRi G.bobTopFl(1); G.flangeR-0.5 G.bobTopFl(1); ...
      G.flangeR G.bobTopFl(1)+0.5; G.flangeR G.bobTopFl(2)-0.5; G.flangeR-0.5 G.bobTopFl(2); 9.6 G.bobTopFl(2)];
bob = gm.revolve(bp, 128);
add('E02_bobbin', gm.xf(bob, eye(3), [ax 0]), 'nylon_black', 'E02', 'Glass-filled nylon bobbin');
% winding: wire texture (pitch = wire diameter), slight layer barrel
pw = 0.77; zc = mean(G.windZ);
wr = @(th,z) G.windRo - 0.30 + 0.22*abs(sin(pi*(z - pw*th/(2*pi))/pw)) + 0.25*(1-((z-zc)/25).^2);
wind = gm.radial(wr, G.windZ(1)+0.01, G.windZ(2)-0.01, 180, round(diff(G.windZ)/pw*6));
add('E02_winding', gm.xf(wind, eye(3), [ax 0]), 'copper', 'E02', '1400 turns 0.71 mm grade-2 enamelled copper');
% kapton tape over the NTC (front-right of the coil)
thN = deg2rad(-50);
kap = gm.revolve([G.windRo+0.32 226; G.windRo+0.42 226; G.windRo+0.42 241; G.windRo+0.32 241], 180, thN-0.32, thN+0.32);
add('E10_kapton_tape', gm.xf(kap, eye(3), [ax 0]), 'kapton', 'E10', 'Polyimide tape securing the winding NTC');
rN = G.windRo + 0.9;
bead = gm.xf(ellipsoid_mesh([1.3 1.0 1.6], 24), eye(3), [ax 0] + [rN*cos(thN) rN*sin(thN) 233.5]);
add('E10_ntc_bead', bead, 'ic_black', 'E10', '10 k NTC thermistor bead (B = 3950)');
% NTC leads (PTFE insulated) and coil flying leads
ntcW = {}; leadsR = {}; leadsB = {}; cu = {}; hsR = {}; hsB = {};
for s = [-1 1]
    th0 = thN + s*0.03;
    p0 = [ax 0] + [rN*cos(th0) rN*sin(th0) 235];
    wp = [p0; p0 + [0 0 6]; [ax 0] + [(G.flangeR+1.5)*cos(th0) (G.flangeR+1.5)*sin(th0) 265]; ...
          [ax 0] + [(G.flangeR+4)*cos(th0) (G.flangeR+4)*sin(th0) 268.5]; [26.5+s*1.2 -26 268.2]; [28+s*2.5 -21 274]; [28+s*2.5 -15 278.8]];
    ntcW{end+1} = gm.sweep(gm.spline3(wp, 0.8), 0.32, 8); %#ok<AGROW>
end
for s = [-1 1]
    th1 = deg2rad(15) + s*0.06;
    q0 = [ax 0] + [ (G.windRo-0.2)*cos(th1) (G.windRo-0.2)*sin(th1) 262.8];
    q1 = [ax 0] + [ (G.flangeR+1)*cos(th1) (G.flangeR+1)*sin(th1) 267.6];
    q2 = [ax 0] + [ 43*cos(th1) 43*sin(th1) 268];
    cu{end+1} = gm.sweep(gm.spline3([q0; q0+[0 0 2.8]; q1; q2], 0.5), 0.36, 8); %#ok<AGROW>
    hsk = gm.sweep(gm.spline3([q2 - [0 0 0]; [ax 0]+[49*cos(th1) 49*sin(th1) 268.5]; [ax 0]+[52*cos(th1) 52*sin(th1) 270]], 0.6), 1.4, 16);
    w = gm.sweep(gm.spline3([[ax 0]+[51*cos(th1) 51*sin(th1) 269.6]; [ax 0]+[56*cos(th1) 56*sin(th1) 274]; ...
        [46 s*3-24 281]; [36 s*3-18 281.2]; [33.6 -15+s*3 281.2]], 0.8), 0.95, 12);
    if s > 0, hsR{end+1} = hsk; leadsR{end+1} = w; else, hsB{end+1} = hsk; leadsB{end+1} = w; end %#ok<AGROW>
end
add('E02_enamel_leads', gm.merge(cu), 'copper', 'E02', 'Coil start/finish leads');
add('E10_ntc_leads', gm.merge(ntcW), 'wire_white', 'E10', 'PTFE insulated NTC leads');

%% ======================= E13 coil connector + cable =====================
% Mini-Fit style 2-way latching connector (receptacle on the coil side,
% plug on the cable) lying on the hanger plate.
cz = hz(2);
recep = gm.merge(gm.box([22 -24 cz], [34 -9 cz+9.6]), gm.box([26 -9 cz+6], [30 -7 cz+9.6]));
plug  = gm.merge(gm.box([22.5 -9 cz+0.3], [33.5 2 cz+9.3]), gm.box([25.5 -12 cz+9.3], [30.5 -7 cz+10.6]));
add('E13_coil_connector', gm.merge(recep, plug), 'nylon_natural', 'E13', 'Locking 2-way coil connector (4.2 mm pitch)');
add('wires_red', gm.merge(gm.merge(leadsR), gm.merge(hsR)), 'wire_red', 'E13', 'Coil + flying lead, heat-shrink');
add('wires_black_leads', gm.merge(gm.merge(leadsB), gm.merge(hsB)), 'wire_black', 'E13', 'Coil - flying lead, heat-shrink');

% coil cable route: plug -> over cross member -> down the back of the
% left vertical -> enclosure front wall gland.
coilRoute = [28 1 cz+4.8; 28 12 cz+5; 20 32 cz+3; 0 36 262; -60 36 262; -84 33 250; -88 31.5 200; ...
             -88 31.5 120; -88 31.5 60; -88 34 36; -88 39 30; -88 46 30];
coilCable = gm.sweep(gm.spline3(coilRoute, 2), 2.6, 18);

%% ======================= M05 tube ======================================
tp = [G.tubeRi+0.4 G.tubeZ(1); G.tubeRo-0.4 G.tubeZ(1); G.tubeRo G.tubeZ(1)+0.4; G.tubeRo G.tubeZ(2)-0.4; ...
      G.tubeRo-0.4 G.tubeZ(2); G.tubeRi+0.4 G.tubeZ(2); G.tubeRi G.tubeZ(2)-0.4; G.tubeRi G.tubeZ(1)+0.4];
add('M05_polycarbonate_tube', gm.xf(gm.revolve(tp, 160), eye(3), [ax 0]), 'pc', 'M05', ...
    'Clear polycarbonate tube 57 OD x 50.8 ID x 150 mm');

%% ======================= pedestal, M10 pad, thumbscrew ==================
pp = [3.2 3; 35.9 3; 35.9 G.pedZ(2)-0.8; 35.1 G.pedZ(2); 28.8 G.pedZ(2); 28.8 G.pedFloor; 3.2 G.pedFloor];
ped = gm.revolve(pp, 128);
fl  = gm.revolve([3.2 0; 39.4 0; 40 0.6; 40 5; 3.2 5], 128);
lay = 0.3;
pw2 = @(th,z) 36 + 0.07*abs(sin(pi*z/lay)) + 0.03*sin(th*3 + z*0.2);
wallP = gm.radial(pw2, 5, G.pedZ(2)-0.9, 128, round((G.pedZ(2)-5.9)/lay*2), false, false);
pedM = gm.merge(ped, fl, wallP);
for a = [90 210 330]   % M4 screw counterbores visible as screw heads
    S{end+1} = gm.xf(button_head(7.6, 2.2, 2.5), eye(3), [ax 5] + [37*cosd(a) 37*sind(a) 0]); %#ok<AGROW>
end
add('M09_pedestal', gm.xf(pedM, eye(3), [ax 0]), 'petg_grey', 'M09', 'Printed PETG pedestal / support guide');
pad = gm.cyl(25, G.pedFloor, G.pedFloor+2.5, 96, 3.6);
add('M10_catch_pad', gm.xf(pad, eye(3), [ax 0]), 'silicone', 'M10', 'Silicone catch pad (tube floor)');
kn = @(th,z) 6 - 0.35*min(tri(mod(th*30/(2*pi) + z/1.2,1)), tri(mod(th*30/(2*pi) - z/1.2,1)));
knob = gm.merge(gm.radial(kn, 44, 51, 120, 60), gm.cyl(2, 35, 44, 24), gm.cyl(5.2, 51, 51.6, 48));
knob = gm.xf(knob, [0 0 1; 0 1 0; -1 0 0], [ax 40]);
add('M09_lock_thumbscrew', knob, 'brass', 'M09', 'Brass knurled thumbscrew (rod height lock)');

%% ======================= M09 moving support rod (BODY FRAME) ==============
cupP = [0 -12; 6.6 -12; 7 -11.6; 7 -2.2; 6.6 -1.6; 4.0 -1.6; 0 -5.6];
cup  = gm.revolve(cupP, 64);
rod  = gm.cyl(3, -165, -11, 48);
rodTip = gm.revolve([0 -166; 2.6 -166; 3 -165.6; 3 -165; 0 -165], 48);
add('M09_support_cup', cup, 'pla_white', 'M09', 'Printed ball cup', 'support');
add('M09_support_rod', gm.merge(rod, rodTip), 'brass', 'M09', 'Brass 6 mm rod (non-magnetic)', 'support');
add('M10_cup_oring', gm.xf(gm.torus(P.support.ringR*1e3, P.support.ringr*1e3, 64, 16), eye(3), [0 0 P.support.cupZoff*1e3]), 'silicone', 'M10', ...
    'Silicone O-ring seat (soft landing)', 'support');
% shift support meshes so their frame origin is the cup frame (already local)

%% ======================= E06 / M07 optical sensor assembly ===============
zw = P.opt.zc*1e3;
hw = P.opt.h*1e3/2;  ww = P.opt.w*1e3/2;  hc = hw + 3;   % collar half-height
ri = G.tubeRo + 0.2; ro = 37;
ga = asind(ww/ri);
col = gm.merge( gm.cyl(ro, zw-hc, zw-hw, 128, ri), gm.cyl(ro, zw+hw, zw+hc, 128, ri), ...
    gm.revolve([ri zw-hw; ro zw-hw; ro zw+hw; ri zw+hw], 128, deg2rad(ga), deg2rad(180-ga)), ...
    gm.revolve([ri zw-hw; ro zw-hw; ro zw+hw; ri zw+hw], 128, deg2rad(180+ga), deg2rad(360-ga)) );
ears = gm.merge(gm.box([-7 36 zw-hc+2], [-1.5 46 zw+hc-2]), gm.box([1.5 36 zw-hc+2], [7 46 zw+hc-2]));
hous = {};
for s = [-1 1]
    hb = gm.box([min(s*36.5, s*55) -11 zw-hc], [max(s*36.5, s*55) 11 zw+hc]);
    hood = gm.box([min(s*55, s*57) -11 zw+hc-3], [max(s*55,s*57) 11 zw+hc]);
    hous{end+1} = gm.merge(hb, hood); %#ok<AGROW>
end
sensorBody = gm.xf(gm.merge(col, ears, gm.merge(hous)), eye(3), [ax 0]);
add('M07_sensor_collar', sensorBody, 'pla_black', 'M07', 'Printed light-tight sensor collar with slit windows');
S{end+1} = gm.xf(gm.xf(gm.merge(gm.cyl(2.75,0,3,24), gm.cyl(1.5,-14,0,16)), [0 0 1;0 1 0;-1 0 0]), eye(3), [ax(1)+7 ax(2)+41 zw]);
% IR LED (T-1 3/4) in the emitter window, photodiode behind the receiver window
led = gm.revolve([0 0; 2.5 0; 2.5 6.2; 2.2 7.4; 1.4 8.3; 0 8.6], 48);
ledFl = gm.cyl(2.9, 0, 1, 48);
ledM = gm.xf(gm.merge(led, ledFl), [0 0 1; 0 1 0; -1 0 0], [ax(1)-44 ax(2) zw]);
add('E06_ir_led', ledM, 'led_ir', 'E06', '940 nm IR LED, 5 mm');
pd = gm.merge(gm.box([34.2 -2.7 zw-2.2], [35.6 2.7 zw+2.2]));
add('E06_photodiode', gm.xf(pd, eye(3), [ax 0]), 'ic_black', 'E06', 'Silicon PIN photodiode (BPW34F class)');
% sensor PCBs + parts
pcbE = gm.box([-57.6 -8 zw-hc+1], [-56 8 zw+hc-1]);  pcbR = gm.box([56 -8 zw-hc+1], [57.6 8 zw+hc-1]);
add('E06_sensor_pcbs', gm.xf(gm.merge(pcbE, pcbR), eye(3), [ax 0]), 'pcb_green', 'E06', 'Emitter / receiver boards');
smd = {gm.box([-58.6 -4 zw+3], [-57.6 -2 zw+4.2]), gm.box([58.6-1 -3 zw-1], [59.4 3 zw+4]), ...
       gm.box([57.6 4 zw+3], [58.4 6 zw+4.2]), gm.box([57.6 -6 zw-6], [58.4 -4 zw-4.8]), gm.box([57.6 -1 zw-7], [58.4 1 zw-5.8])};
add('E06_sensor_ics', gm.xf(gm.merge(smd), eye(3), [ax 0]), 'ic_black', 'E06', 'TIA op-amp, gain resistor, decoupling');
jst = {gm.box([-63.6 -5 zw-hc+0.5], [-57.6 5 zw-4]), gm.box([57.6 -6.2 zw-hc+0.5], [63.6 6.2 zw-4])};
add('E06_sensor_connectors', gm.xf(gm.merge(jst), eye(3), [ax 0]), 'nylon_natural', 'E06', 'JST-PH sensor connectors');
for s = [-1 1], for dz = [-(hc-3) hc-3]
    S{end+1} = gm.xf(gm.xf(button_head(5.5, 1.6, 1.5), [0 0 s; 0 1 0; -s 0 0]), eye(3), [ax(1)+s*57.6 ax(2)+7 zw+dz]); %#ok<AGROW>
end, end
% sensor cables (4-core receiver, 2-core emitter)
eRoute = [ax(1)-60.6 ax(2) zw-6.2; -68 -35 zw-6; -74 -8 zw-20; -77 6 150; -77 6 60; -74 20 26; -70 36 25; -65 46 25];
rRoute = [ax(1)+60.6 ax(2) zw-6.2; 68 -35 zw-6; 74 -8 zw-20; 77 6 150; 77 6 60; 74 30 26; 40 36 25; -38 37 25; -40 46 25];
eCable = gm.sweep(gm.spline3(eRoute, 2), 1.9, 14);
rCable = gm.sweep(gm.spline3(rRoute, 2), 2.2, 14);

%% ======================= E11 hardware stop box ========================
xb = [70 138]; yb = [-120 -52]; zb = [0 56];
ebox = gm.loft({gm.rrect(mean(xb),mean(yb),68,68,6,6), gm.rrect(mean(xb),mean(yb),68,68,6,6), gm.rrect(mean(xb),mean(yb),66,66,5,6)}, [0 54 56]);
add('E11_stop_enclosure', ebox, 'estop_yellow', 'E11', 'Yellow ABS single-hole push-button enclosure');
ec = G.estopPos(1:2);
lab = gm.xf(gm.cyl(30, 0, 0.5, 96, 12), eye(3), [ec 56]);
coll = gm.xf(gm.revolve([11 0; 16 0; 16 2.5; 14 4.5; 11 4.5], 96), eye(3), [ec 56.5]);
add('E11_stop_label_collar', gm.merge(lab, coll), 'estop_yellow2', 'E11', 'Legend plate and guard collar');
mush = gm.revolve([0 0; 9 0; 9 7; 15 7.5; 16.5 9.5; 16.5 11.5; 15 14; 11 15.6; 0 16.2], 96);
add('E11_stop_mushroom', mush, 'estop_red', 'E11', '40 mm latching mushroom stop button (moves when pressed)', 'estop');
add('E11_stop_plunger', gm.cyl(8.6, -6, 0.5, 64), 'estop_red', 'E11', 'Stop button plunger', 'estop');
gl = gm.xf(gm.merge(gm.hexnut(19,4,0), gm.cyl(7,4,12,48)), [1 0 0; 0 0 1; 0 -1 0], [ec(1) yb(2) 22]);
stopRoute = [ec(1) yb(2)+12 22; ec(1) -30 8; 60 0 4; 20 30 4; -10 37 6; -15 40 15; -15 46 15];
sCable = gm.sweep(gm.spline3(stopRoute, 2), 2.3, 14);

%% ======================= M11 electronics enclosure =====================
E = G.enclosure; x0=E(1); x1=E(2); y0=E(3); y1=E(4); z0=E(5); z1=E(6); th=3;
seg = linspace(z0+th, z1-th, 7);
% front/back walls in the (x,z) plane
fw = polyshape([x0+th x1-th x1-th x0+th], [seg(1) seg(1) seg(end) seg(end)]);
for k = [1 3 5]
    fw = union(fw, polyshape([x0 x0+th x0+th x0], [seg(k) seg(k) seg(k+1) seg(k+1)]));
    fw = union(fw, polyshape([x1-th x1 x1 x1-th], [seg(k) seg(k) seg(k+1) seg(k+1)]));
end
fwF = subtract(fw, polyshape(gm.circ(-88, 30, 6.2, 32)));
fwF = subtract(fwF, polyshape(gm.circ(-65, 25, 4.5, 32)));
fwF = subtract(fwF, polyshape(gm.circ(-40, 25, 4.5, 32)));
fwF = subtract(fwF, polyshape(gm.circ(-15, 15, 4.5, 32)));
fwB = subtract(fw, polyshape(gm.circ(-30, 25, 5.5, 32)));
for k = 0:5, fwB = subtract(fwB, polyshape(gm.rrect(-120+k*8, 30, 3, 16, 1.49, 4))); end
toXZ = [1 0 0; 0 0 1; 0 1 0];  % (x,y,z)->(x,z,y)
front = gm.xf(gm.extrude(fwF, 0, th), toXZ, [0 y0 0]);
back  = gm.xf(gm.extrude(fwB, 0, th), toXZ, [0 y1-th 0]);
% side walls in the (y,z) plane
sw = polyshape([y0+th y1-th y1-th y0+th], [seg(1) seg(1) seg(end) seg(end)]);
for k = [2 4 6]
    sw = union(sw, polyshape([y0 y0+th y0+th y0], [seg(k) seg(k) seg(k+1) seg(k+1)]));
    sw = union(sw, polyshape([y1-th y1 y1 y1-th], [seg(k) seg(k) seg(k+1) seg(k+1)]));
end
swL = subtract(sw, polyshape(gm.rrect(81, 16, 12, 8, 1.5, 4)));
toYZ = [0 0 1; 1 0 0; 0 1 0];  % (x,y,z)->(z? ) local x->Y, y->Z, z->X
left  = gm.xf(gm.extrude(swL, 0, th), toYZ, [x0 0 0]);
right = gm.xf(gm.extrude(sw,  0, th), toYZ, [x1-th 0 0]);
bottom = gm.box([x0 y0 z0], [x1 y1 z0+th]);
lidP = polyshape(gm.rrect((x0+x1)/2, (y0+y1)/2, x1-x0, y1-y0, 2, 4));
for k = 0:6, lidP = subtract(lidP, polyshape(gm.rrect(-128+k*7, 81, 3, 40, 1.49, 4))); end
for c = [x0+6 y0+6; x1-6 y0+6; x0+6 y1-6; x1-6 y1-6]'
    lidP = subtract(lidP, polyshape(gm.circ(c(1), c(2), 1.7, 16)));
end
lid = gm.extrude(lidP, z1-th, z1);
add('M11_enclosure_walls', gm.merge(front, back, left, right), 'acrylic_smoke', 'M11', 'Laser-cut 3 mm acrylic enclosure, finger jointed');
add('M11_enclosure_lid_base', gm.merge(lid, bottom), 'acrylic_smoke', 'M11', 'Enclosure lid (vented) and base');
for c = [x0+6 y0+6; x1-6 y0+6; x0+6 y1-6; x1-6 y1-6]'
    S{end+1} = gm.xf(button_head(5.5, 1.6, 1.5), eye(3), [c' z1]); %#ok<AGROW>
end
glands = {gm.xf(gm.merge(gm.hexnut(17,4,0), gm.revolve([0 0;7.5 0;7.5 5;6 9;4 10;0 10],48)), [1 0 0;0 0 1;0 -1 0], [-88 y0 30]), ...
          gl};
add('cable_glands', gm.merge(glands), 'nylon_black', 'M13', 'Nylon cable glands');

%% ======================= E01 NUCLEO-G474RE =============================
nb = [-141 -58.5 46 116]; pz = 13; ptk = 1.6;
pcb = polyshape(gm.rrect(mean(nb(1:2)), mean(nb(3:4)), 82.5, 70, 1.5, 4));
mh = [nb(1)+4 nb(3)+4; nb(2)-4 nb(3)+4; nb(1)+4 nb(4)-4; nb(2)-4 nb(4)-4];
for k=1:4, pcb = subtract(pcb, polyshape(gm.circ(mh(k,1), mh(k,2), 1.6, 20))); end
add('E01_nucleo_pcb', gm.extrude(pcb, pz, pz+ptk), 'pcb_white', 'E01', 'NUCLEO-G474RE board (70 x 82.5 mm)');
top = pz + ptk;
stand = {};
for k=1:4
    stand{end+1} = gm.xf(gm.hexnut(5, pz-3, 0), eye(3), [mh(k,:) 3]); %#ok<AGROW>
end
pbI = [-54 -2 46 116];
mh2 = [pbI(1)+3 pbI(3)+3; pbI(2)-3 pbI(3)+3; pbI(1)+3 pbI(4)-3; pbI(2)-3 pbI(4)-3];
for k=1:4, stand{end+1} = gm.xf(gm.hexnut(5, pz-3, 0), eye(3), [mh2(k,:) 3]); end %#ok<AGROW>
add('pcb_standoffs', gm.merge(stand), 'nylon_natural', 'M12', 'Nylon M3 standoffs');
ics = {}; pins = {}; blk = {}; gold = {}; tin = {};
% main MCU LQFP64, rotated 45 deg as on the Nucleo-64
mcuC = [-96 81];
Rm = gm.rot('z',45);
ics{end+1} = gm.xf(gm.box([-5 -5 0], [5 5 1.4]), Rm, [mcuC top]);
for s = 0:3
    for k = 0:15
        o = -9.375 + k*1.25 + 0.0;  % 0.5 mm pitch scaled: LQFP64 10x10 pitch 0.5 -> 16 pins span 7.5
        o = -3.75 + k*0.5;
        pinM = gm.box([5 o-0.11 0.1], [6 o+0.11 0.3]);
        tin{end+1} = gm.xf(gm.xf(pinM, gm.rot('z', 90*s)), Rm, [mcuC top]); %#ok<AGROW>
    end
end
% ST-LINK MCU, crystal, regulators, passives
ics{end+1} = gm.box([-131 63 top], [-124 70 top+0.9]);
ics{end+1} = gm.box([-122 96 top], [-119 99 top+1.1]);
ics{end+1} = gm.box([-80 60 top], [-77 63 top+1.1]);
rng(7);
for k = 1:46
    c = [nb(1)+8 + rand*(nb(2)-nb(1)-16), nb(3)+10 + rand*(nb(4)-nb(3)-20)];
    if norm(c - mcuC) < 9, continue; end
    r = rand > 0.5;
    sz = [1.6 0.8]; if r, sz = fliplr(sz); end
    if rand > 0.5, ics{end+1} = gm.box([c-sz/2 top], [c+sz/2 top+0.5]); %#ok<AGROW>
    else, blk{end+1} = gm.box([c-sz/2 top], [c+sz/2 top+0.5]); end %#ok<AGROW>
end
tin{end+1} = gm.box([-142 77.25 top], [-136.5 84.75 top+2.6]);   % USB micro-B shell
tin{end+1} = gm.box([-112 59 top], [-106 65 top+0.6]);           % tactile switch bases
tin{end+1} = gm.box([-112 97 top], [-106 103 top+0.6]);
blk{end+1} = gm.box([-111.5 59.5 top+0.6], [-106.5 64.5 top+3.2]);
blk{end+1} = gm.box([-111.5 97.5 top+0.6], [-106.5 102.5 top+3.2]);
blk{end+1} = gm.xf(gm.cyl(1.75, 0, 1.4, 24), eye(3), [-109 100 top+3.2]);  % reset (black)
blueCap = gm.xf(gm.cyl(1.75, 0, 1.4, 24), eye(3), [-109 62 top+3.2]);      % user (blue)
% morpho 2 x 19 male headers top & bottom, Arduino female headers
for yr = [nb(3)+2.2 nb(4)-2.2-2.54]
    x0h = mean(nb(1:2)) + 4 - 19*2.54/2;
    blk{end+1} = gm.box([x0h yr-1.27 top], [x0h+19*2.54 yr+2.54+1.27 top+2.5]); %#ok<AGROW>
    blk{end+1} = gm.box([x0h yr-1.27 pz-2.5], [x0h+19*2.54 yr+2.54+1.27 pz]); %#ok<AGROW>
    for r = 0:1, for k = 0:18
        px = x0h + 1.27 + k*2.54; py = yr + r*2.54;
        gold{end+1} = gm.box([px-0.32 py-0.32 pz-8.5], [px+0.32 py+0.32 top+8.5]); %#ok<AGROW>
    end, end
end
ard = {[-128 54 10], [-100 54 8], [-128 108 8], [-104 108 6]};
for k = 1:numel(ard)
    a = ard{k}; n = a(3);
    blk{end+1} = gm.box([a(1) a(2)-1.27 top], [a(1)+n*2.54 a(2)+1.27 top+8.5]); %#ok<AGROW>
    for j = 0:n-1
        gold{end+1} = gm.box([a(1)+1.27+j*2.54-0.4 a(2)-0.4 top+8.45], [a(1)+1.27+j*2.54+0.4 a(2)+0.4 top+8.55]); %#ok<AGROW>
    end
end
% CN4 SWD + jumpers with caps
blk{end+1} = gm.box([-134 100 top], [-119 102.54 top+2.5]);
blk{end+1} = gm.box([-134 89 top], [-129 94 top+6]);
add('E01_nucleo_ics', gm.merge(ics), 'ic_black', 'E01', 'STM32G474RE LQFP64, ST-LINK MCU, passives');
add('E01_nucleo_plastics', gm.merge(blk), 'nylon_black', 'E01', 'Headers, switches');
add('E01_nucleo_user_button', blueCap, 'button_blue', 'E01', 'B1 user button');
add('E01_header_pins', gm.merge(gold), 'gold', 'E01', 'Gold-plated header pins');
add('E01_nucleo_metal', gm.merge(tin), 'tin', 'E01', 'USB connector shell, MCU leads, switch frames');
ledPwr = gm.box([-120 92 top], [-118.4 92.8 top+0.6]);
add('E01_led_power', ledPwr, 'led_red_on', 'E01', 'LD3 power LED (lit)');
add('E01_led_com', gm.box([-120 88 top], [-118.4 88.8 top+0.6]), 'led_green_on', 'E01', 'LD1 COM LED (lit)');

%% ======================= E14 interface board + E04/E08/E12 ==============
pbz = pz;
prot = gm.box([pbI(1) pbI(3) pbz], [pbI(2) pbI(4) pbz+ptk]);
add('E14_protoboard', prot, 'pcb_green', 'E14', 'Soldered prototype board 52 x 70 mm');
pads = {};
for x = pbI(1)+2.5:2.54:pbI(2)-2.5
    for y = pbI(3)+2.5:2.54:pbI(4)-2.5
        pads{end+1} = gm.box([x-0.8 y-0.8 top], [x+0.8 y+0.8 top+0.04]); %#ok<AGROW>
    end
end
add('E14_pads', gm.merge(pads), 'tin', 'E14', 'Tinned pads');
bl = {}; gd = {}; tn = {}; grn = {}; wht = {};
% E04 DRV8874 carrier on 2 x 1x6 female headers
dc = [-36 101];
for yy = [dc(2)-6.35 dc(2)+6.35]
    bl{end+1} = gm.box([dc(1)-7.62 yy-1.27 top], [dc(1)+7.62 yy+1.27 top+8.5]); %#ok<AGROW>
end
carrier = gm.box([dc(1)-8.9 dc(2)-7.6 top+8.5+2.5], [dc(1)+8.9 dc(2)+7.6 top+8.5+4.1]);
add('E04_driver_carrier_pcb', carrier, 'pcb_blue', 'E04', 'DRV8874 single brushed DC motor driver carrier');
cz2 = top+8.5+4.1;
drvIc = gm.merge(gm.box([dc(1)-2.5 dc(2)-2.2 cz2], [dc(1)+2.5 dc(2)+2.2 cz2+1.0]), ...
                 gm.box([dc(1)+4 dc(2)-3 cz2], [dc(1)+5.6 dc(2)-2.2 cz2+0.6]), gm.box([dc(1)-5.6 dc(2)+2 cz2], [dc(1)-4 dc(2)+2.8 cz2+0.6]));
add('E04_drv8874', drvIc, 'ic_black', 'E04', 'DRV8874 HTSSOP-16 H-bridge');
for yy = [dc(2)-6.35 dc(2)+6.35], for k = 0:5
    px = dc(1)-6.35+k*2.54;
    gd{end+1} = gm.box([px-0.32 yy-0.32 top+5], [px+0.32 yy+0.32 cz2+1.5]); %#ok<AGROW>
end, end
% bulk capacitor 470 uF / 50 V
cc = [-13 104];
capS = gm.xf(gm.revolve([0 0; 6.25 0; 6.25 19; 5.7 19.6; 0 19.6], 64), eye(3), [cc top]);
add('E14_bulk_cap_sleeve', capS, 'cap_sleeve', 'E14', '470 uF 50 V low-ESR electrolytic');
stripe = gm.xf(gm.revolve([6.25 0.5; 6.33 0.5; 6.33 18.5; 6.25 18.5], 64, deg2rad(150), deg2rad(210)), eye(3), [cc top]);
add('E14_bulk_cap_stripe', stripe, 'cap_stripe', 'E14', 'Polarity stripe');
add('E14_bulk_cap_top', gm.xf(gm.cyl(5.7, 19.6, 19.75, 48), eye(3), [cc top]), 'alu_bright', 'E14', 'Can top');
% terminal blocks (5.08 mm) VIN / COIL / STOP
tbX = [-47 -33 -19];
for k = 1:3
    x = tbX(k);
    grn{end+1} = gm.box([x-5.1 48 top], [x+5.1 55.6 top+10]); %#ok<AGROW>
    for j = [-1 1]
        tn{end+1} = gm.xf(gm.cyl(1.6, 0, 0.6, 20), eye(3), [x+j*2.54 52.5 top+10]); %#ok<AGROW>
        bl{end+1} = gm.box([x+j*2.54-1.4 47.95 top+2.5], [x+j*2.54+1.4 48.0 top+5.5]); %#ok<AGROW>
    end
end
add('E14_terminal_blocks', gm.merge(grn), 'terminal_green', 'E13', '5.08 mm screw terminal blocks');
% E12 fuse: PCB clips + 5 x 20 glass fuse
fc = [-36 64]; fzc = top + 5;
for s = [-1 1]
    tn{end+1} = gm.xf(gm.merge(gm.box([-3 -3.2 -5], [3 -2.6 1.8]), gm.box([-3 2.6 -5], [3 3.2 1.8]), gm.box([-3 -3.2 -5],[3 3.2 -4.5])), eye(3), [fc(1)+s*7.5 fc(2) fzc]); %#ok<AGROW>
    tn{end+1} = gm.xf(gm.xf(gm.cyl(2.6, 0, 5.2, 32), [0 0 1;0 1 0;-1 0 0]), eye(3), [fc(1)+s*10-(s>0)*5.2 fc(2) fzc]); %#ok<AGROW>
end
glass = gm.xf(gm.xf(gm.cyl(2.45, -4.9, 4.9, 48), [0 0 1;0 1 0;-1 0 0]), eye(3), [fc fzc]);
add('E12_fuse_glass', glass, 'glass', 'E12', 'T3.15A 5 x 20 mm glass fuse');
add('E12_fuse_element', gm.xf(gm.sweep([-5 0 0; -2 0 0.3; 2 0 -0.3; 5 0 0], 0.12, 6), eye(3), [fc fzc]), 'tin', 'E12', 'Fuse element');
% E08 logic regulator TO-220 + finned heatsink
rc = [-12 76];
to220 = gm.box([rc(1)-5 rc(2)-1 top+3], [rc(1)+5 rc(2)+3.5 top+12]);
tab = gm.extrude(subtract(polyshape([rc(1)-5 rc(1)+5 rc(1)+5 rc(1)-5], [top+12 top+12 top+18.5 top+18.5]), polyshape(gm.circ(rc(1), top+15.6, 1.8, 20))), 0, 1.3);
tab = gm.xf(tab, toXZ, [0 rc(2)-1-1.3 0] + [0 0 0]);
tn{end+1} = tab;
for k = -1:1, tn{end+1} = gm.box([rc(1)+k*2.54-0.4 rc(2)+0.9 top], [rc(1)+k*2.54+0.4 rc(2)+1.4 top+3]); end
fin = polyshape([0 19 19 0], [0 0 2 2]);
for k = 0:5, fin = union(fin, polyshape([0.4+k*3.6 1.6+k*3.6 1.6+k*3.6 0.4+k*3.6], [0 0 12 12])); end
hsink = gm.xf(gm.extrude(fin, 0, 21), diag([1 -1 1]), [rc(1)-9.5 rc(2)-2.3 top+2]);
add('E08_regulator', to220, 'ic_black', 'E08', '7805 TO-220 logic regulator (VM -> 5 V for E5V)');
add('E08_heatsink', hsink, 'heatsink', 'E08', 'Black anodised finned heatsink');
% small caps, resistors with colour bands, JST headers
for c = [-24 82; -6 84]'
    capS2 = gm.xf(gm.revolve([0 0; 2.5 0; 2.5 11; 2.2 11.4; 0 11.4], 32), eye(3), [c' top]);
    bl{end+1} = capS2; %#ok<AGROW>
end
res = {}; bands = {{},{},{},{}};
bandM = {'band_brown','band_black','band_orange','band_gold'};
for k = 0:2
    p0 = [-40 74+k*4 top+1.6];
    res{end+1} = gm.xf(gm.xf(gm.revolve([0 -3.2; 1.1 -3.2; 1.25 -2.4; 1.1 -1.6; 1.1 1.6; 1.25 2.4; 1.1 3.2; 0 3.2], 32), [0 0 1;0 1 0;-1 0 0]), eye(3), p0); %#ok<AGROW>
    tn{end+1} = gm.xf(gm.sweep([-7.6 0 -1.6; -5 0 -1.6; -4.2 0 0; 4.2 0 0; 5 0 -1.6; 7.6 0 -1.6], 0.25, 6), eye(3), p0); %#ok<AGROW>
    bx = [-2.3 -1.2 -0.1 1.9];
    for b = 1:4
        bands{b}{end+1} = gm.xf(gm.xf(gm.cyl(1.17, bx(b)-0.35, bx(b)+0.35, 32), [0 0 1;0 1 0;-1 0 0]), eye(3), p0); %#ok<AGROW>
    end
end
add('E14_resistors', gm.merge(res), 'resistor_body', 'E14', 'NTC divider / IPROPI filter resistors');
for b = 1:4, add(['E14_resistor_' bandM{b}], gm.merge(bands{b}), bandM{b}, 'E14', 'Resistor colour band'); end
for c = {[-51 89 4], [-24 89 2], [-14 89 2]}
    a = c{1}; n = a(3);
    wht{end+1} = gm.merge(gm.box([a(1)-2.5 a(2)-2.5 top], [a(1)+n*2.5+0.0 a(2)+3.3 top+7]), ...
                          gm.box([a(1)-2.1 a(2)-2.1 top+7], [a(1)+n*2.5-0.4 a(2)+2.9 top+7.01])); %#ok<AGROW>
end
add('E14_jst_headers', gm.merge(wht), 'nylon_natural', 'E14', 'JST-XH sensor headers');
add('E14_board_plastics', gm.merge(bl), 'nylon_black', 'E14', 'Header strips, small electrolytics, terminal entries');
add('E14_board_metal', gm.merge(tn), 'tin', 'E14', 'Fuse clips, terminal screws, leads, TO-220 tab');
add('E14_board_gold', gm.merge(gd), 'gold', 'E04', 'Carrier header pins');

% Dupont jumpers Nucleo morpho -> interface board
jcol = {'wire_red','wire_black','wire_yellow','wire_blue','wire_green','wire_orange'};
jmp = cell(1,6); hous = {};
x0h = mean(nb(1:2)) + 4 - 19*2.54/2;
for k = 1:6
    px = x0h + 1.27 + (12+k)*2.54; py = nb(4)-2.2;
    dst = [-52+k*2.54*1.6 113];
    a = [px py top+8.5+14]; b = [dst top+8.5+10];
    mid = (a+b)/2 + [0 0 2+0.5*k];
    jmp{k} = gm.sweep(gm.spline3([a; a+[0 0 4]; mid; b+[0 0 4]; b], 1), 0.65, 10);
    hous{end+1} = gm.box([px-1.27 py-1.27 top+8.5], [px+1.27 py+1.27 top+8.5+14]); %#ok<AGROW>
end
% wiring inside the box from glands to terminals
inW = {gm.sweep(gm.spline3([-88 46 30; -80 50 30; -55 50 24; -35 50 top+5], 2), 0.9, 10)};
add('E09_dupont_housings', gm.merge(hous), 'nylon_black', 'E14', 'Dupont jumper housings');

%% ======================= cables (by colour) ============================
% black: coil cable, stop cable, DC lead, USB cable; grey: sensor cables
gx = G.gpoXZ(1); gz = G.gpoXZ(2); wy = G.wallY;
usbRoute = [-142 81 top+1.3; -150 81 top+1.5; -165 82 14; -185 85 -5; -200 110 G.benchZ+2.4; -170 300 G.benchZ+2.4; ...
            gx-33 wy-22 G.benchZ+2.4; gx-33 wy-20 60; gx-33 wy-19 gz-40];
usb = gm.sweep(gm.spline3(usbRoute, 3), 2.0, 14);
usbPlug = gm.merge(gm.box([-150 77.5 top-0.5], [-144 84.5 top+3.0]), gm.box([-162 77 top-1], [-150 85 top+3.5]));
psuC = [60 215];
dcRoute = [-30 134 25; -30 140 25; -25 160 5; -10 185 G.benchZ+2; 10 205 G.benchZ+2; psuC(1)-70 psuC(2) G.benchZ+12];
dcLead = gm.sweep(gm.spline3(dcRoute, 3), 1.8, 14);
dcJack = gm.xf(gm.merge(gm.hexnut(14, 2.5, 0), gm.cyl(5.5, 2.5, 12, 32)), [1 0 0; 0 0 -1; 0 1 0], [-30 124.5 25]);
dcPlug = gm.xf(gm.cyl(5, 0, 10, 32), [1 0 0; 0 0 -1; 0 1 0]*diag([1 1 -1]), [-30 124.5 25]);
acRoute = [psuC(1)+70 psuC(2) G.benchZ+10; psuC(1)+90 psuC(2)+20 G.benchZ+3.2; gx+45 wy-30 G.benchZ+3.2; ...
            gx+33 wy-16 60; gx+33 wy-14 gz-35];
ac = gm.sweep(gm.spline3(acRoute, 4), 3.2, 16);
add('cables_black', gm.merge(coilCable, sCable, dcLead, usb, ac, usbPlug, dcJack, dcPlug, gm.merge(jmp(2))), 'cable_black', 'E13', ...
    'Coil cable, stop cable, DC lead, USB data cable (E09), mains cord');
add('cables_grey', gm.merge(eCable, rCable), 'cable_grey', 'E06', 'Shielded sensor cables');
add('jumpers_colour_r', jmp{1}, 'wire_red', 'E14', 'Jumper');
add('jumpers_colour_y', jmp{3}, 'wire_yellow', 'E14', 'Jumper');
add('jumpers_colour_b', jmp{4}, 'wire_blue', 'E14', 'Jumper');
add('jumpers_colour_g', jmp{5}, 'wire_green', 'E14', 'Jumper');
add('jumpers_colour_o', gm.merge(jmp{6}, inW{1}), 'wire_orange', 'E14', 'Jumper');

% M13 P-clips on the left vertical (coil cable)
clips = {};
for z = [190 120 60]
    clip = gm.xf(gm.revolve([2.7 -3; 3.9 -3; 3.9 3; 2.7 3], 32, deg2rad(20), deg2rad(340)), gm.rot('x',90), [0 0 0]);
    clips{end+1} = gm.xf(clip, eye(3), [-88 31.5+0.3 z]); %#ok<AGROW>
end
add('M13_cable_clips', gm.merge(clips), 'nylon_natural', 'M13', 'Nylon cable P-clips');

%% ======================= E07 supply brick on the bench ===================
brick = gm.loft({gm.rrect(psuC(1), psuC(2), 120, 52, 8, 6), gm.rrect(psuC(1), psuC(2), 124, 56, 10, 6), ...
    gm.rrect(psuC(1), psuC(2), 124, 56, 10, 6), gm.rrect(psuC(1), psuC(2), 118, 50, 7, 6)}, G.benchZ + [0 3 29 33]);
add('E07_supply_brick', brick, 'psu_black', 'E07', '24 V 2.5 A enclosed adapter (RCM)');
add('E07_supply_label', gm.box([psuC(1)-35 psuC(2)-18 G.benchZ+33], [psuC(1)+35 psuC(2)+18 G.benchZ+33.1]), 'label_silver', 'E07', 'Rating label');
strain = {gm.xf(gm.revolve([0 0; 4.5 0; 3 12; 0 12], 32), [0 0 -1; 0 1 0; 1 0 0], [psuC(1)-62 psuC(2) G.benchZ+12]), ...
          gm.xf(gm.revolve([0 0; 5.5 0; 4 14; 0 14], 32), [0 0 1; 0 1 0; -1 0 0], [psuC(1)+62 psuC(2) G.benchZ+10])};
add('E07_strain_reliefs', gm.merge(strain), 'cable_black', 'E07', 'Cord strain reliefs');


%% ======================= lab wall + AS/NZS 3112 power outlets ===========
wy = G.wallY; gx = G.gpoXZ(1); gz = G.gpoXZ(2);
add('lab_wall', gm.box([-500 wy G.benchZ-30], [500 wy+20 G.benchZ+620]), 'wall_paint', '-', 'Painted lab wall behind the bench (context)');
add('lab_splashback_trim', gm.box([-500 wy-2 G.benchZ], [500 wy G.benchZ+12]), 'al_anod', '-', 'Aluminium splashback trim');
% ---- lab room for the Unreal Engine view only (body 'room': not in Multibody)
% bench top at 900 mm above the floor; floor, bench frame and the wall below
zf = G.benchZ - 900;                                   % floor level (rig frame, mm)
add('room_floor', gm.box([-2000 -1500 zf-20], [2000 wy+20 zf]), 'floor_vinyl', '-', 'Lab floor (vinyl)', 'room');
add('room_wall_lower', gm.box([-2000 wy zf], [2000 wy+20 G.benchZ-30]), 'wall_paint', '-', 'Wall below the bench', 'room');
add('room_wall_sides', gm.merge(gm.box([-2000 wy zf], [-500 wy+20 G.benchZ+1500]), gm.box([500 wy zf], [2000 wy+20 G.benchZ+1500]), ...
    gm.box([-500 wy G.benchZ+620], [500 wy+20 G.benchZ+1500])), 'wall_paint', '-', 'Rest of the wall', 'room');
legs = {};
for lx = [-470 470], for ly = [-300 340]
    legs{end+1} = gm.box([lx-20 ly-20 zf], [lx+20 ly+20 G.benchZ-30]); %#ok<AGROW>
end, end
rails = {gm.box([-470 -320 zf+120], [470 -280 zf+150]), gm.box([-470 320 zf+120], [470 360 zf+150]), ...
         gm.box([-490 -320 G.benchZ-80], [490 360 G.benchZ-30])};
add('room_bench_frame', gm.merge(gm.merge(legs), gm.merge(rails)), 'steel_powder', '-', 'Powder-coated steel bench frame', 'room');
add('room_skirting', gm.box([-2000 wy-12 zf], [2000 wy zf+90]), 'nylon_black', '-', 'Skirting board', 'room');
% ---- lab props (body 'room': shown in Multibody Explorer only when the
% lab scene is switched on, see model/add_lab_scene.m). Visual context only.
bz = G.benchZ;
% monitor on the left, angled towards the rig, showing a gap step response
mw = 400; mh = 250; mz = 115;                               % screen size, bottom edge above the bench [mm]
monR = gm.rot('z', 24); monT = [-335 250 bz];
mon = @(m) gm.xf(m, monR, monT);
shell = gm.merge(gm.extrude(polyshape(gm.rrect(0, 45, 220, 150, 20, 8)), 0, 8), ...
    gm.box([-22 52 8], [22 70 mz+40]), gm.box([-mw/2-10 14 mz-12], [mw/2+10 44 mz+mh+10]));
add('room_monitor_shell', mon(shell), 'nylon_black', '-', 'Lab monitor (stand, bezel, back shell)', 'room');
add('room_monitor_screen', mon(gm.box([-mw/2 12.5 mz], [mw/2 14 mz+mh])), 'screen_bg', '-', 'Monitor screen', 'room');
grd = {};
for gx2 = linspace(-mw/2+20, mw/2-20, 9), grd{end+1} = gm.box([gx2-0.5 12.2 mz+15], [gx2+0.5 12.5 mz+mh-15]); end %#ok<AGROW>
for gz2 = linspace(mz+15, mz+mh-15, 7), grd{end+1} = gm.box([-mw/2+20 12.2 gz2-0.5], [mw/2-20 12.5 gz2+0.5]); end %#ok<AGROW>
add('room_monitor_grid', mon(gm.merge(grd)), 'grid_dim', '-', 'Scope graticule on the monitor', 'room');
tt = linspace(0, 1, 160)'; stp = 1 - exp(-7*tt).*cos(22*tt);     % damped step response
tr1 = [-mw/2+20 + tt*(mw-40), 11.8 + 0*tt, mz + 45 + 0.55*(mh-90)*stp];
tr2 = [-mw/2+20 + tt*(mw-40), 11.8 + 0*tt, mz + 45 + 0.55*(mh-90)*(tt > 0.02)];
add('room_monitor_trace', mon(gm.sweep(tr1, 1.3, 6)), 'trace_green', '-', 'Gap trace on the monitor', 'room');
add('room_monitor_ref', mon(gm.sweep(tr2, 0.9, 6)), 'trace_yellow', '-', 'Set-point trace on the monitor', 'room');
% bench instrument (oscilloscope) on the right, angled towards the rig
insR = gm.rot('z', -16); insT = [355 240 bz];
ins = @(m) gm.xf(m, insR, insT);
add('room_scope_body', ins(gm.merge(gm.box([-130 -85 6], [130 95 150]), ...
    gm.box([-120 -80 0], [-100 -60 6]), gm.box([100 -80 0], [120 -60 6]))), 'instr_grey', '-', 'Bench oscilloscope body', 'room');
add('room_scope_front', ins(gm.box([-132 -90 4], [132 -85 152])), 'pla_black', '-', 'Oscilloscope front panel', 'room');
add('room_scope_display', ins(gm.box([-118 -91.5 50], [10 -90 140])), 'screen_bg', '-', 'Oscilloscope display', 'room');
ts2 = linspace(0, 1, 120)';
sq = [-110 + ts2*112, -92 + 0*ts2, 95 + 22*tanh(8*sin(2*pi*2*ts2))];
add('room_scope_trace', ins(gm.sweep(sq, 0.9, 6)), 'trace_yellow', '-', 'Oscilloscope trace', 'room');
knobs = {};
for kx = [35 70 105], for kz = [75 120]
    knobs{end+1} = gm.xf(gm.cyl(9, 0, 12, 24), gm.rot('x', 90), [kx -90 kz]); %#ok<AGROW>
end, end
for kx = [30 52 74 96 118], knobs{end+1} = gm.box([kx-7 -94 26], [kx+7 -90 36]); end %#ok<AGROW>
add('room_scope_knobs', ins(gm.merge(knobs)), 'al_anod', '-', 'Oscilloscope knobs and keys', 'room');
% wall shelf with parts bins above the outlets
sz = bz + 525; sy = wy - 210;
add('room_shelf_board', gm.box([-460 sy sz], [460 wy sz+18]), 'shelf_wood', '-', 'Wall shelf', 'room');
brk = {};
for bx = [-390 390]
    brk{end+1} = gm.box([bx-4 wy-12 sz-150], [bx+4 wy sz]); %#ok<AGROW>
    brk{end+1} = gm.box([bx-4 sy+10 sz-10], [bx+4 wy sz]); %#ok<AGROW>
end
add('room_shelf_brackets', gm.merge(brk), 'steel_powder', '-', 'Shelf brackets', 'room');
bin = @(x0) gm.merge(gm.box([x0 sy+15 sz+18], [x0+150 wy-10 sz+128]), gm.box([x0+10 sy+5 sz+18], [x0+140 sy+15 sz+70]));
add('room_bins_blue', gm.merge(bin(-440), bin(-280), bin(120)), 'bin_blue', '-', 'Parts bins', 'room');
add('room_bins_orange', gm.merge(bin(-120), bin(280)), 'bin_orange', '-', 'Parts bins', 'room');
add('room_wire_spools', gm.merge(gm.xf(gm.cyl(45, -30, 30, 40), gm.rot('y', 90), [60 sy+90 sz+63]), ...
    gm.xf(gm.cyl(45, -30, 30, 40), gm.rot('y', 90), [60+70 sy+90 sz+63])), 'copper', '-', 'Magnet wire spools', 'room');
% window band along the back wall (bright sky panes behind the bench)
wz = [bz + 700, bz + 1450]; wx = [-1900 1900];
add('room_window_panes', gm.box([wx(1) wy-3 wz(1)], [wx(2) wy-1 wz(2)]), 'window_sky', '-', 'Windows', 'room');
fr = {gm.box([wx(1) wy-40 wz(1)-20], [wx(2) wy wz(1)]), gm.box([wx(1) wy-12 wz(2)], [wx(2) wy wz(2)+25]), ...
      gm.box([wx(1) wy-12 wz(1)+480], [wx(2) wy wz(1)+500])};
for mx = linspace(wx(1), wx(2), 8), fr{end+1} = gm.box([mx-15 wy-12 wz(1)], [mx+15 wy wz(2)]); end %#ok<AGROW>
add('room_window_frames', gm.merge(fr), 'steel_powder', '-', 'Window frames and sill', 'room');
% local outlet frame: x right, y up, z out of the wall  ->  world (x, -z, y)
toWorld = @(m, cx, cz) gm.xf(m, [1 0 0; 0 0 -1; 0 1 0], [cx wy cz]);
dbl = gm.loft({gm.rrect(0,0,120,75,7,8), gm.rrect(0,0,120,75,7,8), gm.rrect(0,0,114,69,5,8)}, [0 6 9]);
sgl = gm.loft({gm.rrect(0,0,75,75,7,8), gm.rrect(0,0,75,75,7,8), gm.rrect(0,0,69,69,5,8)}, [0 6 9]);
add('AS3112_outlet_plates', gm.merge(toWorld(dbl, gx, gz), toWorld(sgl, G.gpo1XZ(1), G.gpo1XZ(2))), ...
    'outlet_white', 'E07', 'Switched double + single general power outlets (AS/NZS 3112, 10 A 250 V)');
sockets  = [gx-33 gz; gx+33 gz; G.gpo1XZ(1)-12 G.gpo1XZ(2)];
switches = [gx-8 gz; gx+8 gz; G.gpo1XZ(1)+20 G.gpo1XZ(2)];
rec = {}; slots = {}; rock = {}; onFlag = {};
for k = 1:3
    c = sockets(k,:);
    rec{end+1} = toWorld(gm.extrude(polyshape(gm.rrect(0,0,30,34,6,6)), 9, 9.15), c(1), c(2)); %#ok<AGROW>
    % active / neutral flat pins at 30 deg (tops converging), earth vertical below
    for sgn = [-1 1]
        sl = gm.xf(gm.box([-0.9 -3.6 9.15], [0.9 3.6 9.25]), gm.rot('z', -sgn*30), [sgn*7.0 3.5 0]);
        slots{end+1} = toWorld(sl, c(1), c(2)); %#ok<AGROW>
    end
    slots{end+1} = toWorld(gm.box([-0.9 -4.5 9.15], [0.9 4.5 9.25]), c(1), c(2)-8); %#ok<AGROW>
    r = gm.loft({gm.rrect(0,0,10,18,2,4), gm.rrect(0,0,9,17,1.8,4)}, [9 12.5]);
    rock{end+1} = toWorld(r, switches(k,1), switches(k,2)); %#ok<AGROW>
    if k < 3
        onFlag{end+1} = toWorld(gm.box([-3 4.5 12.5], [3 7.5 12.8]), switches(k,1), switches(k,2)); %#ok<AGROW>
    end
end
add('AS3112_socket_faces', gm.merge(rec), 'outlet_white2', 'E07', 'Socket recesses');
add('AS3112_socket_slots', gm.merge(slots), 'slot_black', 'E07', 'Active, neutral (30 deg) and earth slots');
add('AS3112_rocker_switches', gm.merge(rock), 'outlet_white', 'E07', 'Outlet rocker switches');
add('AS3112_switch_on_flags', gm.merge(onFlag), 'estop_red', 'E07', 'Red ON indicators (switched on)');
% moulded 3-pin AU plug on the 24 V adapter mains cord (right socket)
plugB = gm.loft({gm.rrect(0,-2,31,38,9,8), gm.rrect(0,-2,33,40,10,8), gm.rrect(0,-2,33,40,10,8), gm.rrect(0,-2,30,36,8,8)}, [9.3 11 30 33]);
grip = {};
for k = -2:2
    grip{end+1} = gm.box([-16.7 -2+k*5-0.8 15], [-16.3 -2+k*5+0.8 28]); %#ok<AGROW>
    grip{end+1} = gm.box([16.3 -2+k*5-0.8 15], [16.7 -2+k*5+0.8 28]); %#ok<AGROW>
end
relief = gm.xf(gm.revolve([0 0; 6 0; 4 14; 3.2 16; 0 16], 32), gm.rot('x', 90), [0 -21 21]);
add('AS3112_plug_adapter', toWorld(gm.merge(plugB, gm.merge(grip), relief), gx+33, gz), 'cable_black', 'E07', ...
    'Moulded 3-pin AU plug, 24 V adapter mains cord');
% USB wall charger with integral AU pins (left socket) feeding the Nucleo USB
chg = gm.loft({gm.rrect(0,-4,40,46,6,8), gm.rrect(0,-4,42,48,7,8), gm.rrect(0,-4,42,48,7,8), gm.rrect(0,-4,39,45,5,8)}, [9.3 11 36 39]);
add('E09_usb_wall_charger', toWorld(chg, gx-33, gz), 'outlet_white', 'E09', '5 V 2.4 A USB wall charger, AU pins (RCM)');
add('E09_usb_a_plug', toWorld(gm.box([-8 -40 17], [8 -28 27]), gx-33, gz), 'cable_black', 'E09', 'USB-A plug overmould');
add('E09_usb_a_shell', toWorld(gm.box([-6.5 -28 19], [6.5 -24 25]), gx-33, gz), 'tin', 'E09', 'USB-A plug shell');

%% ======================= gap ruler beside the tube =======================
% White acrylic scale with laser-engraved graduations that read the AIR GAP
% directly: 0 at the pole face, 1 mm minor, 5 mm mid, 10 mm major ticks.
phi = G.rulerAng; dR = [cosd(phi) sind(phi) 0]; tR = [sind(phi) -cosd(phi) 0];
Rr = [tR' dR' [0;0;1]];                     % local x = tangential, y = outwards, z = up
org = [ax 0] + G.rulerR*dR;
zr = G.rulerZ; zp = G.poleZ; yf = 1.5;
add('ruler_body', gm.xf(gm.box([-6 0 zr(1)], [6 yf zr(2)]), Rr, org), 'acrylic_white', 'M06', 'Engraved acrylic gap scale (0 = pole face)');
add('ruler_foot', gm.xf(gm.box([-8 -3 zr(1)], [8 4.5 zr(1)+7]), Rr, org), 'pla_black', 'M06', 'Printed ruler foot on the upper retaining plate');
S{end+1} = gm.xf(gm.merge(gm.xf(button_head(5.5,1.6,1.5), gm.rot('x',-90), [-5 4.5 zr(1)+3.5]), ...
                          gm.xf(button_head(5.5,1.6,1.5), gm.rot('x',-90), [5 4.5 zr(1)+3.5])), Rr, org);
tk = {}; dg = {};
for mm = 0:45
    z = zp - mm;
    if z < zr(1) + 9, break; end
    if mod(mm,10) == 0, L = 6.0; elseif mod(mm,5) == 0, L = 4.2; else, L = 2.6; end
    tk{end+1} = engrave([6-L z], [6 z], 0.26); %#ok<AGROW>
    if mod(mm,10) == 0, dg{end+1} = stroke_number(mm, -5.3, z - (mm==0)*1.6, 2.6); end %#ok<AGROW>
end
dg{end+1} = stroke_text('mm', -5.3, zp - 35, 2.0);
ticks = gm.xf(gm.merge(gm.merge(tk), gm.merge(dg)), [1 0 0; 0 0 1; 0 1 0], [0 yf 0]);   % (x,z,depth) -> (x,y,z)
ticks = gm.xf(ticks, diag([-1 1 1]));   % local +x is the viewer's left: mirror so figures read correctly
add('ruler_graduations', gm.xf(ticks, Rr, org), 'slot_black', 'M06', 'Laser-engraved graduations and figures');
nom = gm.xf(engrave([-5.6 zp-P.gap0*1e3], [5.5 zp-P.gap0*1e3], 0.3), [1 0 0; 0 0 1; 0 1 0], [0 yf+0.02 0]);
add('ruler_nominal_mark', gm.xf(nom, Rr, org), 'estop_red', 'M06', 'Red line at the nominal 5 mm gap');

%% ======================= fasteners (all stainless) =====================
add('M12_fasteners', gm.merge(S), 'steel_ss', 'M12', 'A2 stainless button-head screws, nut and washer');
add('E02_thermal_spacer', spacer, 'zinc', 'M04', 'Zinc-plated steel spacer (coil heat path)');

save(fullfile(outDir, 'parts_manifest.mat'), 'parts');
fprintf('Wrote %d parts.\n', numel(parts));
end

%% =================================================================== helpers
function y = tri(f)
y = 1 - abs(2*f - 1);
end

function p = arc(cx, cy, r, a0, a1)
a = deg2rad(linspace(a0, a1, 9))';
p = [cx + r*cos(a), cy + r*sin(a)];
end

function p = rrect_front(x0, x1, y0, y1, r)
% rectangle with the two front (low-y) corners rounded
a1 = deg2rad(linspace(180, 270, 10))'; a2 = deg2rad(linspace(270, 360, 10))';
p = [x1 y1; x0 y1; [x0+r+r*cos(a1), y0+r+r*sin(a1)]; [x1-r+r*cos(a2), y0+r+r*sin(a2)]];
end

function p = unique_rows_keep(p)
[~, i] = unique(round(p*1e6), 'rows', 'stable'); p = p(sort(i),:);
end

function m = chamfered_plate(outerFn, holes, z0, z1, ch)
% plate with chamfered outer edge, straight-walled holes
o0 = outerFn(ch); o1 = outerFn(0);
side = gm.loft({o0, o1, o1, o0}, [z0 z0+ch z1-ch z1], false, false);
hx = cellfun(@(h) h(:,1), holes, 'UniformOutput', false);
hy = cellfun(@(h) h(:,2), holes, 'UniformOutput', false);
ps = polyshape([{o0(:,1)}, hx], [{o0(:,2)}, hy]);
top = gm.cap2d(ps, true); top.V(:,3) = z1;
bot = gm.cap2d(ps, false); bot.V(:,3) = z0;
m = gm.merge(side, top, bot);
for k = 1:numel(holes), m = gm.merge(m, gm.wall(holes{k}, z0, z1, true)); end
end

function m = button_head(d, k, socket)
% ISO 7380 style button head, base at z=0, axis +z, with a hex-ish socket
r = d/2; s = socket/2;
a = linspace(0, 1, 10)';
dome = [r - (r-s*1.45)*a.^1.4, 0.45*k + (k-0.45*k)*sin(a*pi/2)];
prof = [0 0; r 0; r 0.3*k; dome; s*1.15 k; s*1.15 k-0.6*socket; 0 k-0.6*socket];
prof = prof([true; any(diff(prof),2)],:);
m = gm.revolve(prof, 40);
end

function m = ellipsoid_mesh(r, n)
[x,y,z] = sphere(n);
fv = surf2patch(r(1)*x, r(2)*y, r(3)*z, 'triangles');
m.V = fv.vertices; m.F = fv.faces;
if gm.volume(m) < 0, m.F = m.F(:,[1 3 2]); end
m = gm.clean(m);
end

function vs = vslot_profile()
% 20 x 20 V-slot style profile (mm) with centre bore.
side = [5.7 10; 3.1 7.4; 3.1 6.2; 5.1 6.2; 2.5 3.6; -2.5 3.6; -5.1 6.2; -3.1 6.2; -3.1 7.4; -5.7 10];
p = [];
for k = 0:3
    R = [cosd(90*k) -sind(90*k); sind(90*k) cosd(90*k)];
    a = deg2rad(linspace(0, 90, 6))' + deg2rad(90*k);
    cnr = (R*[8.5; 8.5]).' + 1.5*[cos(a) sin(a)];
    p = [p; cnr; side*R.']; %#ok<AGROW>
end
c = gm.circ(0,0,2.1,24);
vs = polyshape({p(:,1), c(:,1)}, {p(:,2), c(:,2)});
end

function m = corner_bracket()
leg = polyshape({[0 20 20 0]', gm.circ(11.5,0,2.75,24)*[1 0;0 1]*[1;0]}, {[-10 -10 10 10]', gm.circ(11.5,0,2.75,24)*[0;1]});
legA = gm.extrude(leg, 0, 3);                         % (u, v, w)
legB = gm.xf(gm.extrude(leg, 0, 3), [0 0 1; 0 1 0; 1 0 0]);   % swap u<->w
tri2 = polyshape([3 19.5 3], [3 3 19.5]);
g1 = gm.xf(gm.extrude(tri2, -10, -8), [1 0 0; 0 0 1; 0 1 0]);   % (u,w,v)->(u,v,w)
g2 = gm.xf(gm.extrude(tri2, 8, 10), [1 0 0; 0 0 1; 0 1 0]);
m = gm.merge(legA, legB, g1, g2);
end

function m = stroke_number(n, x0, zc, h)
% vector digits from thin engraved strokes, left-aligned at x0
str = num2str(n); m = struct('V',zeros(0,3),'F',zeros(0,3));
w = 0.6*h; gp = 0.35*h;
for k = 1:numel(str), m = gm.merge(m, digit(str(k), x0 + (k-1)*(w+gp), zc, w, h)); end
end

function m = stroke_text(str, x0, zc, h)
m = struct('V',zeros(0,3),'F',zeros(0,3)); w = 0.75*h;
for k = 1:numel(str)
    xs = x0 + (k-1)*(w + 0.3*h);
    if str(k) == 'm'
        m = gm.merge(m, engrave([xs zc-h/2], [xs zc+h/4], 0.22), engrave([xs zc+h/4], [xs+w zc+h/4], 0.22), ...
                        engrave([xs+w/2 zc+h/4], [xs+w/2 zc-h/2], 0.22), engrave([xs+w zc+h/4], [xs+w zc-h/2], 0.22));
    end
end
end

function m = digit(ch, x0, zc, w, h)
% seven-segment strokes a..g
P = struct('a',[x0 zc+h/2; x0+w zc+h/2], 'b',[x0+w zc+h/2; x0+w zc], 'c',[x0+w zc; x0+w zc-h/2], ...
    'd',[x0 zc-h/2; x0+w zc-h/2], 'e',[x0 zc; x0 zc-h/2], 'f',[x0 zc+h/2; x0 zc], 'g',[x0 zc; x0+w zc]);
tbl = {'abcdef','bc','abged','abgcd','fgbc','afgcd','afgedc','abc','abcdefg','abcfgd'};
segs = tbl{ch - '0' + 1}; m = struct('V',zeros(0,3),'F',zeros(0,3));
for q = segs, e = P.(q); m = gm.merge(m, engrave(e(1,:), e(2,:), 0.28)); end
end

function m = engrave(a, b, wd)
% engraved stroke of width wd between 2D points a, b in the (x, z) plane, depth 0.06
d = b - a; t = d/norm(d); nrm = [-t(2) t(1)]*wd/2; e = wd/2*t;
p = [a - e + nrm; b + e + nrm; b + e - nrm; a - e - nrm];
m = gm.extrude(polyshape(p(:,1), p(:,2)), 0, 0.06);
end

function M = materials()
% Visual properties: rgb diffuse, opacity, specular rgb, shininess, emissive
mk = @(rgb, op, spec, sh) struct('rgb', rgb, 'opacity', op, 'spec', [spec spec spec 1], 'shin', sh, 'emis', [0 0 0 1]);
M.laminate      = mk([0.83 0.81 0.76], 1, 0.10, 6);
M.al_blast      = mk([0.74 0.75 0.77], 1, 0.35, 14);
M.al_anod       = mk([0.80 0.81 0.83], 1, 0.60, 38);
M.al_cast       = mk([0.68 0.69 0.70], 1, 0.30, 10);
M.steel_ss      = mk([0.72 0.73 0.75], 1, 0.90, 80);
M.zinc          = mk([0.80 0.80 0.74], 1, 0.70, 50);
M.iron          = mk([0.46 0.47 0.49], 1, 0.80, 60);
M.copper        = mk([0.78 0.40 0.17], 1, 0.95, 90);  M.copper.spec = [1.0 0.75 0.55 1];
M.nylon_black   = mk([0.07 0.07 0.08], 1, 0.20, 10);
M.nylon_natural = mk([0.92 0.90 0.82], 1, 0.25, 15);
M.pc            = mk([0.86 0.93 0.98], 0.17, 1.00, 110);
M.acrylic       = mk([0.86 0.93 0.97], 0.30, 1.00, 110);
M.acrylic_smoke = mk([0.20 0.22 0.25], 0.45, 1.00, 100);
M.petg_grey     = mk([0.25 0.26 0.28], 1, 0.25, 15);
M.pla_black     = mk([0.05 0.05 0.06], 1, 0.15, 8);
M.pla_white     = mk([0.93 0.93 0.90], 1, 0.20, 12);
M.silicone      = mk([0.78 0.14 0.11], 1, 0.30, 20);
M.rubber        = mk([0.04 0.04 0.04], 1, 0.10, 5);
M.brass         = mk([0.82 0.64 0.30], 1, 0.90, 70);  M.brass.spec = [1 0.9 0.6 1];
M.kapton        = mk([0.92 0.55 0.10], 0.70, 0.80, 60);
M.pcb_white     = mk([0.94 0.94 0.92], 1, 0.30, 25);
M.pcb_green     = mk([0.07 0.36 0.19], 1, 0.50, 40);
M.pcb_blue      = mk([0.10 0.22 0.55], 1, 0.50, 40);
M.ic_black      = mk([0.06 0.06 0.07], 1, 0.30, 20);
M.gold          = mk([0.86 0.68 0.26], 1, 0.90, 80);  M.gold.spec = [1 0.85 0.5 1];
M.tin           = mk([0.80 0.80 0.82], 1, 0.80, 60);
M.wire_red      = mk([0.80 0.07 0.05], 1, 0.50, 40);
M.wire_black    = mk([0.05 0.05 0.05], 1, 0.50, 40);
M.wire_white    = mk([0.95 0.95 0.95], 1, 0.40, 30);
M.wire_yellow   = mk([0.95 0.80 0.10], 1, 0.50, 40);
M.wire_blue     = mk([0.10 0.25 0.80], 1, 0.50, 40);
M.wire_green    = mk([0.10 0.60 0.20], 1, 0.50, 40);
M.wire_orange   = mk([0.95 0.45 0.05], 1, 0.50, 40);
M.cable_black   = mk([0.07 0.07 0.08], 1, 0.35, 25);
M.cable_grey    = mk([0.45 0.46 0.48], 1, 0.35, 25);
M.terminal_green= mk([0.10 0.55 0.27], 1, 0.30, 20);
M.estop_red     = mk([0.82 0.04 0.03], 1, 0.70, 60);
M.estop_yellow  = mk([0.96 0.78 0.04], 1, 0.40, 30);
M.estop_yellow2 = mk([0.98 0.85 0.10], 1, 0.50, 30);
M.glass         = mk([0.90 0.95 0.95], 0.35, 1.00, 120);
M.led_ir        = mk([0.55 0.60 0.85], 0.65, 1.00, 120);
M.cap_sleeve    = mk([0.08 0.10 0.28], 1, 0.60, 40);
M.cap_stripe    = mk([0.75 0.77 0.80], 1, 0.50, 30);
M.alu_bright    = mk([0.88 0.88 0.90], 1, 0.90, 80);
M.heatsink      = mk([0.08 0.08 0.09], 1, 0.30, 15);
M.resistor_body = mk([0.86 0.76 0.56], 1, 0.30, 20);
M.band_brown    = mk([0.40 0.20 0.05], 1, 0.30, 20);
M.band_black    = mk([0.03 0.03 0.03], 1, 0.30, 20);
M.band_orange   = mk([0.95 0.45 0.05], 1, 0.30, 20);
M.band_gold     = mk([0.85 0.68 0.25], 1, 0.80, 60);
M.button_blue   = mk([0.05 0.30 0.85], 1, 0.40, 30);
M.psu_black     = mk([0.09 0.09 0.10], 1, 0.25, 15);
M.label_silver  = mk([0.75 0.76 0.78], 1, 0.60, 40);
M.led_red_on    = mk([1.00 0.15 0.10], 1, 0.80, 60);  M.led_red_on.emis = [0.9 0.1 0.05 1];
M.led_green_on  = mk([0.20 1.00 0.25], 1, 0.80, 60);  M.led_green_on.emis = [0.1 0.8 0.1 1];
M.chrome        = mk([0.80 0.81 0.83], 1, 1.00, 128);
M.wall_paint    = mk([0.90 0.89 0.85], 1, 0.05, 4);
M.floor_vinyl   = mk([0.42 0.44 0.46], 1, 0.30, 20);
M.steel_powder  = mk([0.22 0.24 0.27], 1, 0.40, 30);
M.outlet_white  = mk([0.97 0.97 0.95], 1, 0.70, 60);
M.outlet_white2 = mk([0.92 0.92 0.90], 1, 0.50, 40);
M.slot_black    = mk([0.02 0.02 0.02], 1, 0.10, 5);
M.acrylic_white = mk([0.97 0.97 0.96], 1, 0.80, 90);
% lab scene props
M.screen_bg     = mk([0.03 0.05 0.09], 1, 0.90, 100); M.screen_bg.emis = [0.02 0.04 0.08 1];
M.grid_dim      = mk([0.20 0.30 0.36], 1, 0.10, 5);   M.grid_dim.emis = [0.10 0.16 0.20 1];
M.trace_green   = mk([0.30 1.00 0.45], 1, 0.30, 20);  M.trace_green.emis = [0.25 0.95 0.40 1];
M.trace_yellow  = mk([1.00 0.85 0.20], 1, 0.30, 20);  M.trace_yellow.emis = [0.95 0.80 0.15 1];
M.instr_grey    = mk([0.72 0.73 0.74], 1, 0.30, 20);
M.shelf_wood    = mk([0.78 0.64 0.46], 1, 0.12, 8);
M.bin_blue      = mk([0.12 0.34 0.72], 1, 0.35, 25);
M.bin_orange    = mk([0.94 0.50 0.10], 1, 0.35, 25);
M.window_sky    = mk([0.80 0.89 0.97], 1, 0.10, 5);   M.window_sky.emis = [0.60 0.72 0.84 1];
end
