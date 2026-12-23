function make_images(lessons)
%MAKE_IMAGES Draw again the pictures used in the tutorial pages.
%   make_images         runs every lesson and saves its figures in tutorials/images
%   make_images([1 3])  does it only for lessons 1 and 3
%   make_images([])     only takes the snapshot of play_with_the_arm
here = fileparts(mfilename('fullpath'));
files = dir(fullfile(here, 'lesson*.m'));
if nargin < 1, lessons = 1:numel(files); end
visibility = get(groot, 'defaultFigureVisible');
restore = onCleanup(@() set(groot, 'defaultFigureVisible', visibility));
set(groot, 'defaultFigureVisible', 'off');
if nargin < 1 || isempty(lessons)
    fig = play_with_the_arm();
    if exist('theme', 'file'), theme(fig, 'light'); end     % themes exist since R2025a
    exportapp(fig, fullfile(here, 'images', 'play_with_the_arm.png'));
    close(fig);
end
for k = lessons
    before = findall(groot, 'Type', 'figure');
    fprintf('\n===== %s =====\n', files(k).name);
    run_lesson(fullfile(here, files(k).name));
    figures = setdiff(findall(groot, 'Type', 'figure'), before);
    for f = figures(:)'
        if exist('theme', 'file'), theme(f, 'light'); end
        exportgraphics(f, fullfile(here, 'images', [f.Name '.png']), ...
            'Resolution', 130, 'BackgroundColor', 'white');
        close(f);
    end
end
end

function run_lesson(file)
% Each lesson gets its own workspace, so they cannot see each other's variables.
run(file);
end
