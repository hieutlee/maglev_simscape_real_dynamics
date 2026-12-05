function f = maglev_output(name)
%MAGLEV_OUTPUT  Where a generated image or video is saved.
%   f = maglev_output('x.png')        -> <project>/captures/x.png
%   f = maglev_output('docs/x.png')   -> <project>/docs/x.png
%   f = maglev_output('C:\any\x.png') -> unchanged (absolute path)
%   f = maglev_output()               -> <project>/captures (the folder)
%
%   One rule for every tool that writes pictures (preview_cad,
%   unreal_preview, plot_maglev_results, capture_showcase):
%     captures/  everything generated: renders, run dashboards, videos,
%                stills. Git-ignored, safe to delete.
%     docs/      only the curated images the README shows. Committed. To
%                update one, pass 'docs/<name>.png' explicitly.
%   Relative paths are taken from the project root, not the current
%   folder, so the result is the same wherever MATLAB is.
root = fileparts(fileparts(mfilename('fullpath')));
if nargin < 1 || isempty(name)
    f = fullfile(root, 'captures');
elseif isAbsolute(name)
    f = name;
elseif any(name == '/' | name == '\')
    f = fullfile(root, name);
else
    f = fullfile(root, 'captures', name);
end
if nargin < 1 || isempty(name), d = f; else, d = fileparts(f); end
if ~exist(d, 'dir'), mkdir(d); end
end

function tf = isAbsolute(p)
tf = (numel(p) >= 2 && p(2) == ':') || startsWith(p, '\\') || startsWith(p, '/');
end
