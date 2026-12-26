function arrangeSystem(sys, opts)
%ARRANGESYSTEM Lay out one Simulink system left to right.
%   arrangeSystem(SYS) styles, then places, the blocks of SYS (one level,
%   not its children) in columns by signal flow: Inports and source blocks
%   in the left column, Outports and Terminators in the right column,
%   everything else in between by longest path from the sources. Feedback
%   edges are found by depth-first search and left out of the column
%   assignment, so loops through a Unit Delay do not push blocks to the
%   right. Inports and Outports keep port-number order; other columns use
%   repeated barycenter sweeps to reduce line crossings. A Mux is at most
%   15 wide; Merge and the other bars are 25 wide. Those bars are then
%   heightened so their ports meet the lines that feed them. All lines
%   are redrawn by routeLines: each line starts on the source exit port,
%   runs straight where level, otherwise jogs exactly halfway between the
%   two ports, with the signal name on that original line. Blocks with no
%   lines at all are set out in a near-square grid below the connected
%   blocks, in name order. Every block shows its name.
%
%   A Unit Delay is drawn reversed (facing left) only when its inport is
%   before the block the signal exited, that is, when the delayed signal
%   returns to a block at or left of the driver. A forward Delay stays
%   facing right in its own column.
%
%   arrangeSystem(SYS, OPTS) takes name-value fields:
%     ColumnGap  horizontal space between columns (default 120)
%     RowGap     vertical space between blocks (default 50)
%     Sweeps     barycenter sweep pairs (default 12)
%     Style      apply the house block sizes first (default true), so
%                sizes and placement run as one pass
%     ReverseDelays  reverse a Unit Delay only when it feeds a block at
%                    or left of its driver (default true)
%     TermLead   line length from a port to its Terminator (default 40)
%     MaxGrow    largest height factor straighten may apply to a block to
%                meet its inputs straight; beyond it lines jog (default 2)
%
%   Each Terminator sits TermLead right of the port that drives it, level
%   with it, and the one column gap used everywhere is widened to fit it
%   and its name, so blocks stay equally spaced and no line crosses.
%   Blocks in later columns are resized and moved so their input lines run
%   straight (see straighten).
%
%   The model is changed but not saved.
%
%   Example:
%     load_system('HelloWorld2_coder');
%     arrangeSystem('HelloWorld2_coder/Sw1Filters/Sw1Algorithm');

arguments
    sys {mustBeTextScalar}
    opts.ColumnGap (1,1) double = 120
    opts.RowGap (1,1) double = 50
    opts.Sweeps (1,1) double = 12
    opts.Style (1,1) logical = true
    opts.ReverseDelays (1,1) logical = true
    opts.TermLead (1,1) double = 40
    opts.MaxGrow (1,1) double = 2
end

blocks = find_system(sys, 'SearchDepth', 1, 'LookUnderMasks', 'all', ...
    'FollowLinks', 'on', 'Type', 'Block');
blocks = blocks(~strcmp(blocks, getfullname(sys)));
handles = get_param(blocks, 'Handle');
handles = [handles{:}];
n = numel(handles);
if n == 0
    return
end
showAllNames(sys, handles);
if opts.Style
    styleBlocks(handles);
end

[edges, conns] = collectConnections(handles);
kind = classifyBlocks(handles);
isTerm = strcmp(kind, 'term');
toTerm = isTerm(edges(:, 2));
termEdges = edges(toTerm, :);
allConns = conns;
edges = edges(~toTerm, :);
conns = conns(~toTerm);
opts.ColumnGap = max(opts.ColumnGap, termSpace(handles(isTerm), opts));
rank = assignColumns(n, edges, kind);
order = orderColumns(rank, edges, opts.Sweeps);
order = orderPorts(order, rank, handles, kind);
order = sinkLongEdges(order, rank, edges);
driver = zeros(1, n);
if opts.ReverseDelays
    [rank, order, driver] = tuckDelays(handles, rank, order, edges);
else
    faceDelaysRight(handles);
end
linked = false(1, n);
linked(edges(:, 1)) = true;
linked(edges(:, 2)) = true;
bottom = placeBlocks(handles, rank, order, linked, opts);
alignEnds(handles, rank, edges, conns, driver > 0, opts);
straighten(handles, rank, order, edges, conns, driver > 0, opts);
fitBars(handles, conns, opts);
alignDelays(handles, driver);
linked(termEdges(:, 2)) = true;
bottom = max(bottom, placeTerminators(handles, termEdges, allConns(toTerm), allConns, opts));
placeGrid(handles(~linked), bottom, opts);
conns = allConns;
clearCorridors(handles, conns, opts);
clearPaths(handles, conns, opts);
alignDelays(handles, driver);
tuckDelayRows(handles, driver, opts);
alignEnds(handles, rank, edges, conns, driver > 0, opts);
straighten(handles, rank, order, edges, conns, driver > 0, opts);
dropForwardDelays(handles, edges, driver, opts);
fitBars(handles, conns, opts);
alignBarInputs(handles, conns);
clearBarRows(handles, conns, opts);
alignEnds(handles, rank, edges, conns, driver > 0, opts);
alignSinks(handles, conns);
routeLines(sys, handles, conns);
end

function [edges, conns] = collectConnections(handles)
%COLLECTCONNECTIONS Block-index edges and port-handle connections.
%   EDGES rows are [src dst srcPortFraction dstPortFraction].
%   CONNS is a struct array of source port, destination port and name.
idx = containers.Map('KeyType', 'double', 'ValueType', 'double');
for k = 1:numel(handles)
    idx(handles(k)) = k;
end
edges = zeros(0, 4);
conns = struct('src', {}, 'dst', {}, 'name', {});
for k = 1:numel(handles)
    ph = get_param(handles(k), 'PortHandles');
    nOut = numel(ph.Outport);
    for p = 1:nOut
        line = get_param(ph.Outport(p), 'Line');
        if line == -1
            continue
        end
        name = get_param(line, 'Name');
        dstPorts = get_param(line, 'DstPortHandle');
        for d = dstPorts(dstPorts ~= -1).'
            dstBlock = get_param(get_param(d, 'Parent'), 'Handle');
            if ~isKey(idx, dstBlock)
                continue
            end
            dph = get_param(dstBlock, 'PortHandles');
            inPorts = [dph.Inport dph.Enable dph.Trigger];
            dIdx = find(inPorts == d, 1);
            if isempty(dIdx)
                dIdx = 1;
            end
            edges(end+1, :) = [k, idx(dstBlock), ...
                p / (nOut + 1), dIdx / (numel(inPorts) + 1)]; %#ok<AGROW>
            conns(end+1) = struct('src', ph.Outport(p), 'dst', d, ...
                'name', name); %#ok<AGROW>
        end
    end
end
end

function kind = classifyBlocks(handles)
%CLASSIFYBLOCKS 'in' for left-column blocks, 'out' for right, 'term' for
%   Terminators (placed beside their driver), '' otherwise.
left = {'Inport', 'InportShadow', 'FromWorkspace', 'FromFile'};
right = {'Outport', 'ToWorkspace', 'ToFile', 'Scope'};
kind = repmat({''}, 1, numel(handles));
for k = 1:numel(handles)
    bt = get_param(handles(k), 'BlockType');
    if strcmp(bt, 'Terminator')
        kind{k} = 'term';
    elseif any(strcmp(bt, left))
        kind{k} = 'in';
    elseif any(strcmp(bt, right))
        kind{k} = 'out';
    end
end
end

function rank = assignColumns(n, edges, kind)
%ASSIGNCOLUMNS Longest-path column per block, ignoring feedback edges.
adj = cell(1, n);
for e = 1:size(edges, 1)
    adj{edges(e, 1)}(end+1) = e;
end
isIn = strcmp(kind, 'in');
isOut = strcmp(kind, 'out');
indeg = accumarray(edges(:, 2), 1, [n 1]).';

% Depth-first search from Inports, then other sources, then the rest;
% an edge into a block still on the stack closes a loop.
state = zeros(1, n);
back = false(1, size(edges, 1));
starts = [find(isIn), find(~isIn & indeg == 0), 1:n];
for s = starts
    if state(s) == 0
        visit(s);
    end
end

forward = edges(~back, 1:2);
rank = zeros(1, n);
rank(~isIn) = 1;
for pass = 1:n
    changed = false;
    for e = 1:size(forward, 1)
        a = forward(e, 1);
        b = forward(e, 2);
        if ~isIn(b) && rank(b) < rank(a) + 1
            rank(b) = rank(a) + 1;
            changed = true;
        end
    end
    if ~changed
        break
    end
end
% A block that has no inputs sits one column left of its first reader.
for k = find(~isIn & indeg == 0 & ~isOut)
    readers = forward(forward(:, 1) == k, 2);
    if ~isempty(readers)
        rank(k) = max(1, min(rank(readers)) - 1);
    end
end
inner = rank(~isIn & ~isOut);
lastColumn = max([inner, 0]) + 1;
rank(isOut) = lastColumn;
rank(isIn) = 0;
% Then each inner block moves as far right as its readers allow, so blocks
% doing the same job at the same depth from the outputs share a column.
% An inner block with no readers (only Terminators, which are placed
% later) ends in the last inner column.
hasReader = false(1, n);
hasReader(forward(:, 1)) = true;
sinks = ~isIn & ~isOut & ~hasReader & indeg > 0;
rank(sinks) = lastColumn - 1;
for pass = 1:n
    changed = false;
    for k = find(~isIn & ~isOut)
        readers = forward(forward(:, 1) == k, 2);
        if ~isempty(readers) && min(rank(readers)) - 1 > rank(k)
            rank(k) = min(rank(readers)) - 1;
            changed = true;
        end
    end
    if ~changed
        break
    end
end

    function visit(v)
        state(v) = 1;
        for edgeIdx = adj{v}
            w = edges(edgeIdx, 2);
            if state(w) == 1
                back(edgeIdx) = true;
            elseif state(w) == 0
                visit(w);
            end
        end
        state(v) = 2;
    end
end

function order = orderColumns(rank, edges, sweeps)
%ORDERCOLUMNS Row position of each block in its column, by barycenter.
%   Keeps the ordering with the fewest crossings seen.
n = numel(rank);
order = zeros(1, n);
for c = unique(rank)
    members = find(rank == c);
    order(members) = 1:numel(members);
end
best = order;
bestCross = countCrossings(order, rank, edges);
cols = unique(rank);
for s = 1:sweeps
    order = sweep(order, cols(2:end), 1);
    order = sweep(order, fliplr(cols(1:end-1)), 2);
    cross = countCrossings(order, rank, edges);
    if cross < bestCross
        best = order;
        bestCross = cross;
    end
end
order = best;

    function order = sweep(order, columns, side)
        % side 1: place by upstream neighbours; side 2: by downstream.
        for col = columns
            members = find(rank == col);
            bary = order(members);
            for m = 1:numel(members)
                link = edges(:, 3 - side) == members(m);
                nb = edges(link, side);
                frac = edges(link, 2 + side);
                if ~isempty(nb)
                    bary(m) = mean(order(nb) + frac.');
                end
            end
            [~, sorted] = sort(bary);
            order(members(sorted)) = 1:numel(members);
        end
    end
end

function cross = countCrossings(order, rank, edges)
%COUNTCROSSINGS Crossings between straight lines of adjacent columns.
y1 = order(edges(:, 1)) + edges(:, 3).';
y2 = order(edges(:, 2)) + edges(:, 4).';
x1 = rank(edges(:, 1));
x2 = rank(edges(:, 2));
cross = 0;
for a = 1:size(edges, 1)
    for b = a+1:size(edges, 1)
        if x1(a) == x1(b) && x2(a) == x2(b)
            cross = cross + ((y1(a) - y1(b)) * (y2(a) - y2(b)) < 0);
        end
    end
end
end

function bottom = placeBlocks(handles, rank, order, active, opts)
%PLACEBLOCKS Set positions of ACTIVE blocks from column and row.
%   Columns are centred vertically. BOTTOM is the lowest edge placed, or
%   the top margin when no block is active.
bottom = 40;
handles = handles(active);
rank = rank(active);
order = order(active);
n = numel(handles);
if n == 0
    return
end
sz = zeros(n, 2);
for k = 1:n
    p = get_param(handles(k), 'Position');
    sz(k, :) = [p(3) - p(1), p(4) - p(2)];
end
cols = unique(rank);
heights = zeros(size(cols));
for i = 1:numel(cols)
    members = rank == cols(i);
    heights(i) = sum(sz(members, 2)) + opts.RowGap * (nnz(members) - 1);
end
tallest = max(heights);
x = 40;
for i = 1:numel(cols)
    members = find(rank == cols(i));
    [~, s] = sort(order(members));
    members = members(s);
    width = max(sz(members, 1));
    y = 40 + (tallest - heights(i)) / 2;
    for k = members
        left = x + (width - sz(k, 1)) / 2;
        set_param(handles(k), 'Position', ...
            round([left, y, left + sz(k, 1), y + sz(k, 2)]));
        bottom = max(bottom, y + sz(k, 2));
        y = y + sz(k, 2) + opts.RowGap;
    end
    x = x + width + opts.ColumnGap;
end
bottom = bottom + 2 * opts.RowGap;
end

function [rank, order, driver] = tuckDelays(handles, rank, order, edges)
%TUCKDELAYS Reverse a Unit Delay only when its delayed signal returns.
%   The delay is backwards when a reader sits at or left of the block the
%   signal exited. DRIVER(k) is that driver, or 0 when the delay stays
%   facing right in the forward columns.
driver = zeros(1, numel(handles));
for k = 1:numel(handles)
    if ~strcmp(get_param(handles(k), 'BlockType'), 'UnitDelay')
        continue
    end
    src = edges(edges(:, 2) == k, 1);
    if isempty(src) || src(1) == k
        set_param(handles(k), 'Orientation', 'right');
        continue
    end
    readers = edges(edges(:, 1) == k, 2);
    returns = ~isempty(readers) && any(rank(readers) <= rank(src(1)));
    if ~returns
        set_param(handles(k), 'Orientation', 'right');
        continue
    end
    driver(k) = src(1);
    rank(k) = rank(src(1));
    order(k) = order(src(1)) + 0.5;
    set_param(handles(k), 'Orientation', 'left');
end
end

function alignSinks(handles, conns)
%ALIGNSINKS Put each Outport level with the port that drives it.
for k = 1:numel(handles)
    if ~strcmp(get_param(handles(k), 'BlockType'), 'Outport')
        continue
    end
    ph = get_param(handles(k), 'PortHandles');
    hit = find([conns.dst] == ph.Inport, 1);
    if isempty(hit)
        continue
    end
    srcY = get_param(conns(hit).src, 'Position');
    got = get_param(ph.Inport, 'Position');
    p = get_param(handles(k), 'Position');
    set_param(handles(k), 'Position', ...
        round(p + (srcY(2) - got(2)) * [0 1 0 1]));
end
end

function dropForwardDelays(handles, edges, driver, opts)
%DROPFORWARDDELAYS Put a forward Delay below the straight trunk.
%   When the driver also feeds a later block, that later line stays level
%   and the Delay drops below the driver so its jog is the branch.
for k = 1:numel(handles)
    if driver(k) > 0 || ~strcmp(get_param(handles(k), 'BlockType'), 'UnitDelay')
        continue
    end
    src = edges(edges(:, 2) == k, 1);
    if isempty(src)
        continue
    end
    src = src(1);
    others = edges(edges(:, 1) == src, 2);
    others = others(others ~= k);
    if isempty(others)
        continue
    end
    sp = get_param(handles(src), 'Position');
    p = get_param(handles(k), 'Position');
    w = p(3) - p(1);
    h = p(4) - p(2);
    left = sp(3) + opts.ColumnGap / 2 - w / 2;
    top = sp(4) + opts.RowGap;
    set_param(handles(k), 'Position', round([left, top, left + w, top + h]));
    set_param(handles(k), 'Orientation', 'right');
end
end

function faceDelaysRight(handles)
%FACEDELAYSRIGHT Leave every Unit Delay facing the forward direction.
for k = 1:numel(handles)
    if strcmp(get_param(handles(k), 'BlockType'), 'UnitDelay')
        set_param(handles(k), 'Orientation', 'right');
    end
end
end

function alignDelays(handles, driver)
%ALIGNDELAYS Put each tucked Unit Delay's right edge on its driver's.
for k = find(driver > 0)
    p = get_param(handles(k), 'Position');
    s = get_param(handles(driver(k)), 'Position');
    w = p(3) - p(1);
    set_param(handles(k), 'Position', [s(3) - w, p(2), s(3), p(4)]);
end
end

function tuckDelayRows(handles, driver, opts)
%TUCKDELAYROWS Put each tucked Unit Delay just below its driver.
for k = find(driver > 0)
    p = get_param(handles(k), 'Position');
    s = get_param(handles(driver(k)), 'Position');
    h = p(4) - p(2);
    top = s(4) + opts.RowGap;
    set_param(handles(k), 'Position', [p(1), top, p(3), top + h]);
end
end

function alignEnds(handles, rank, edges, conns, skip, ~)
%ALIGNENDS Line up the first column with the ports it drives.
%   Each block in the first column moves level with the input port it
%   drives, so its line runs straight (straighten handles later columns). Blocks are then pushed apart, keeping
%   that order, until no two are closer than 10 plus the height of the
%   upper block's name, which is below RowGap so ports on one block can
%   be met straight. Blocks marked in
%   SKIP keep their place.
first = min(rank);
last = max(rank);
if first == last
    return
end
for c = first
    members = find(rank == c & ~skip);
    target = nan(size(members));
    for m = 1:numel(members)
        if c == first
            e = find(edges(:, 1) == members(m), 1);
        else
            e = find(edges(:, 2) == members(m), 1);
        end
        if ~isempty(e)
            if c == first
                port = conns(e).dst;
            else
                port = conns(e).src;
            end
            xy = get_param(port, 'Position');
            target(m) = xy(2);
        end
    end
    keep = ~isnan(target);
    members = members(keep);
    target = target(keep);
    [target, s] = sort(target);
    members = members(s);
    floorY = -inf;
    for m = 1:numel(members)
        p = get_param(handles(members(m)), 'Position');
        h = p(4) - p(2);
        upper = max(target(m) - h / 2, floorY);
        set_param(handles(members(m)), 'Position', ...
            round([p(1), upper, p(3), upper + h]));
        floorY = upper + h + 10 + nameHeight(handles(members(m)));
    end
end
end

function placeGrid(handles, top, opts)
%PLACEGRID Set out unconnected blocks in a near-square grid from TOP.
%   Each block is centred in a cell as large as the largest block.
n = numel(handles);
if n == 0
    return
end
names = get_param(handles, 'Name');
[~, s] = sort(lower(string(names)));
handles = handles(s);
sz = zeros(n, 2);
for k = 1:n
    p = get_param(handles(k), 'Position');
    sz(k, :) = [p(3) - p(1), p(4) - p(2)];
end
cellSize = max(sz, [], 1) + [opts.ColumnGap, opts.RowGap];
perRow = ceil(sqrt(n));
for k = 1:n
    col = mod(k - 1, perRow);
    row = floor((k - 1) / perRow);
    left = 40 + col * cellSize(1) + (cellSize(1) - opts.ColumnGap - sz(k, 1)) / 2;
    upper = top + row * cellSize(2) + (cellSize(2) - opts.RowGap - sz(k, 2)) / 2;
    set_param(handles(k), 'Position', ...
        round([left, upper, left + sz(k, 1), upper + sz(k, 2)]));
end
end

function routeLines(sys, handles, conns)
%ROUTELINES Delete every line and draw it again by the house rules.
%   Each destination is drawn from the source exit port:
%     Straight  when the two ports share a Y, the line is that original
%               run, and the signal name goes on it.
%     Jog       otherwise the line leaves the port, runs level to the
%               midpoint of the two port X values, drops or rises there,
%               and runs level into the destination. That is -----|___
%               rather than a jog at either end.
%   A later destination of the same port is a branch that also starts on
%   the exit port, so the named line stays the original run and not a
%   stub that continues on the fork.
%   A path that would cross a block is drawn with smart autorouting.
lines = find_system(sys, 'SearchDepth', 1, 'FindAll', 'on', ...
    'Type', 'line');
delete_line(lines);
rects = zeros(numel(handles), 4);
owners = zeros(numel(handles), 1);
for k = 1:numel(handles)
    rects(k, :) = get_param(handles(k), 'Position');
    owners(k) = handles(k);
end
src = [conns.src];
sources = reshape(unique(src), 1, []);
for i = 1:numel(sources)
    s = sources(i);
    group = conns(src == s);
    from = get_param(s, 'Position');
    srcBlk = get_param(get_param(s, 'Parent'), 'Handle');
    to = zeros(numel(group), 2);
    dstBlk = zeros(1, numel(group));
    for g = 1:numel(group)
        to(g, :) = get_param(group(g).dst, 'Position');
        dstBlk(g) = get_param(get_param(group(g).dst, 'Parent'), 'Handle');
    end
    level = find(abs(to(:, 2).' - from(2)) <= 1, 1);
    order = 1:numel(group);
    if ~isempty(level)
        order = [level, order(order ~= level)];
    end
    primary = order(1);
    primaryPts = jogPoints(from, to(primary, :), group(primary).dst);
    drawOne(sys, s, group(primary).dst, primaryPts, ...
        rects, owners, srcBlk, dstBlk(primary));
    for g = order(2:end)
        pts = jogPoints(from, to(g, :), group(g).dst);
        drawOne(sys, s, group(g).dst, pts, rects, owners, srcBlk, dstBlk(g));
    end
    % After a fan-out Simulink keeps a stub at the port and starts each
    % destination on that exit port. Name the primary destination line.
    nameLine(get_param(group(primary).dst, 'Line'), group(1).name);
end
end

function line = drawOne(sys, src, dst, pts, rects, owners, srcBlk, dstBlk)
%DRAWONE Connect SRC to DST, then put the house path on that line.
%   The line is created from the exit port so a branch stays attached
%   there. POINTS are applied afterwards so the original run, not a stub,
%   carries the path to DST.
if isConnected(dst)
    line = get_param(dst, 'Line');
    return
end
line = add_line(sys, src, dst);
if pathHits(rects, owners, pts, srcBlk, dstBlk)
    set_param(line, 'Points', pts);
    if pathHits(rects, owners, get_param(line, 'Points'), srcBlk, dstBlk)
        delete_line(line);
        line = add_line(sys, src, dst, 'autorouting', 'smart');
    end
else
    applyPoints(line, pts);
end
end

function applyPoints(line, pts)
%APPLYPOINTS Set POINTS when the line still exists.
if line == -1
    return
end
try
    set_param(line, 'Points', pts);
catch
end
end

function pts = jogPoints(from, to, dst)
%JOGPOINTS Straight when level, otherwise one jog halfway between the ports.
%   A destination on the bottom or top of its block is entered vertically
%   after that same halfway X, so the jog still sits midway.
if abs(from(2) - to(2)) <= 1 && ~verticalPort(dst)
    pts = [from; to];
    return
end
jogX = round((from(1) + to(1)) / 2);
if verticalPort(dst)
    side = 12;
    if portSide(dst) == "top"
        side = -12;
    end
    pts = [from; jogX from(2); jogX to(2) + side; to(1) to(2) + side; to];
    return
end
pts = [from; jogX from(2); jogX to(2); to];
end

function tf = verticalPort(port)
%VERTICALPORT True when PORT sits on the top or bottom of its block.
tf = any(portSide(port) == ["top", "bottom"]);
end

function side = portSide(port)
%PORTSIDE 'left', 'right', 'top' or 'bottom' from the port and block box.
blk = get_param(get_param(port, 'Parent'), 'Handle');
p = get_param(blk, 'Position');
xy = get_param(port, 'Position');
if xy(2) > p(4)
    side = "bottom";
elseif xy(2) < p(2)
    side = "top";
elseif xy(1) < p(1)
    side = "left";
else
    side = "right";
end
end

function tf = pathHits(rects, owners, pts, srcBlk, dstBlk)
%PATHHITS True when a segment of PTS runs through a block other than the ends.
tf = false;
for s = 1:size(pts, 1) - 1
    a = pts(s, :);
    b = pts(s + 1, :);
    for k = 1:size(rects, 1)
        if owners(k) == srcBlk || owners(k) == dstBlk
            continue
        end
        if segmentHits(rects(k, :), a, b)
            tf = true;
            return
        end
    end
end
end

function tf = segmentHits(rect, a, b)
%SEGMENTHITS True when the axis-aligned segment A-B enters RECT.
if a(2) == b(2)
    y = a(1) * 0 + a(2);
    x0 = min(a(1), b(1));
    x1 = max(a(1), b(1));
    tf = rect(2) < y && rect(4) > y && rect(3) > x0 + 1 && rect(1) < x1 - 1;
elseif a(1) == b(1)
    x = a(1);
    y0 = min(a(2), b(2));
    y1 = max(a(2), b(2));
    tf = rect(1) < x && rect(3) > x && rect(4) > y0 + 1 && rect(2) < y1 - 1;
else
    tf = true;
end
end

function line = nameLine(line, name)
%NAMELINE Name LINE before any branch is added, so the label shows once,
%   on this line.
if ~isempty(name) && line ~= -1
    set_param(line, 'Name', name);
end
end

function tf = isConnected(port)
%ISCONNECTED True when a line already ends on PORT.
tf = get_param(port, 'Line') ~= -1;
end

function gap = termSpace(terms, opts)
%TERMSPACE Column gap that fits a Terminator and its name beside a port.
gap = 0;
for k = 1:numel(terms)
    p = get_param(terms(k), 'Position');
    fontSize = get_param(terms(k), 'FontSize');
    if fontSize <= 0
        fontSize = 10;
    end
    label = 0.65 * fontSize * strlength(get_param(terms(k), 'Name'));
    width = max(p(3) - p(1), label);
    gap = max(gap, opts.TermLead + width + opts.TermLead);
end
gap = ceil(gap);
end

function bottom = placeTerminators(handles, termEdges, termConns, allConns, opts)
%PLACETERMINATORS Put each Terminator beside its driver when that port
%   has no other reader, otherwise below the driver so the forward line
%   stays clear. BOTTOM is the lowest edge placed.
bottom = 0;
for e = 1:size(termEdges, 1)
    h = handles(termEdges(e, 2));
    xy = get_param(termConns(e).src, 'Position');
    p = get_param(h, 'Position');
    w = p(3) - p(1);
    t = p(4) - p(2);
    readers = nnz([allConns.src] == termConns(e).src);
    if readers > 1
        srcBlk = get_param(get_param(termConns(e).src, 'Parent'), 'Handle');
        sp = get_param(srcBlk, 'Position');
        left = sp(1);
        top = sp(4) + opts.RowGap;
        for d = 1:numel(handles)
            if ~strcmp(get_param(handles(d), 'BlockType'), 'UnitDelay')
                continue
            end
            dp = get_param(handles(d), 'Position');
            if abs(dp(3) - sp(3)) <= 1 && dp(2) >= sp(4) - 1
                top = max(top, dp(4) + opts.RowGap);
            end
        end
        set_param(h, 'Position', round([left, top, left + w, top + t]));
        bottom = max(bottom, top + t + 2 * opts.RowGap);
    else
        left = xy(1) + opts.TermLead;
        set_param(h, 'Position', round([left, xy(2) - t / 2, left + w, xy(2) + t / 2]));
        bottom = max(bottom, xy(2) + t / 2 + 2 * opts.RowGap);
    end
end
end

function straighten(handles, rank, order, edges, conns, skip, opts)
%STRAIGHTEN Size and move blocks so their input lines run straight.
%   Column by column, left to right. Only inputs from the column just to
%   the left count; lines from further left jog. A block whose every input is driven
%   from an earlier column by equally spaced ports is resized so its own
%   ports have that pitch, and moved level with them. A block with any
%   other inputs, or that would shrink or grow by more than MaxGrow
%   (its styled size is a minimum), keeps its size
%   (its other lines jog) and is moved so its first driven input is level with its
%   source. Blocks in a column are then pushed apart, keeping order,
%   until no two are closer than RowGap. Blocks marked in SKIP stay.
cols = unique(rank);
for c = cols(2:end)
    members = find(rank == c & ~skip);
    [~, s] = sort(order(members));
    members = members(s);
    prev = cols(find(cols == c) - 1);
    members = byTarget(members, handles, rank, edges, conns, prev);
    for k = members
        in = find(edges(:, 2) == k & rank(edges(:, 1)).' == prev);
        if isempty(in)
            continue
        end
        ph = get_param(handles(k), 'PortHandles');
        nIn = numel(ph.Inport);
        idx = zeros(size(in));
        srcY = zeros(size(in));
        for m = 1:numel(in)
            i = find(ph.Inport == conns(in(m)).dst, 1);
            if isempty(i)
                i = 0;
            end
            idx(m) = i;
            xy = get_param(conns(in(m)).src, 'Position');
            srcY(m) = xy(2);
        end
        [idx, s] = sort(idx);
        srcY = srcY(s);
        p = get_param(handles(k), 'Position');
        h = p(4) - p(2);
        if nIn >= 2 && isequal(idx(:).', 1:nIn) && ...
                all(abs(diff(srcY, 2)) <= 1) && srcY(2) > srcY(1) && ...
                ~fixedSize(handles(k))
            % Port spacing differs between block types, so the pitch is
            % measured and the height scaled to match it.
            got = portY(ph.Inport(1:2));
            scale = (srcY(2) - srcY(1)) / (got(2) - got(1));
            if scale < 1 || scale > opts.MaxGrow
                scale = 1;
            end
            h = h * scale;
            set_param(handles(k), 'Position', round([p(1), p(2), p(3), p(2) + h]));
        elseif idx(1) == 0
            continue
        end
        p = get_param(handles(k), 'Position');
        got = portY(ph.Inport(idx(1)));
        set_param(handles(k), 'Position', p + round(srcY(1) - got) * [0 1 0 1]);
    end
    floorY = -inf;
    for k = members
        p = get_param(handles(k), 'Position');
        if p(2) < floorY
            p([2 4]) = p([2 4]) + (floorY - p(2));
            set_param(handles(k), 'Position', round(p));
        end
        floorY = p(4) + opts.RowGap;
    end
end
end

function y = portY(ports)
%PORTY Vertical position of each port.
y = zeros(size(ports));
for k = 1:numel(ports)
    xy = get_param(ports(k), 'Position');
    y(k) = xy(2);
end
end

function h = nameHeight(blk)
%NAMEHEIGHT Space a block's name takes below it: 0 when hidden.
%   An automatic name such as In1 is hidden by HideAutomaticName.
h = 0;
if strcmp(get_param(blk, 'ShowName'), 'off')
    return
end
auto = ~isempty(regexp(get_param(blk, 'Name'), '^(In|Out)\d+$', 'once'));
if auto && strcmp(get_param(blk, 'HideAutomaticName'), 'on')
    return
end
fontSize = get_param(blk, 'FontSize');
if fontSize <= 0
    fontSize = 10;
end
h = ceil(1.6 * fontSize);
end

function order = orderPorts(order, rank, handles, kind)
%ORDERPORTS Keep Inports and Outports in port-number order.
ends = find(strcmp(kind, 'in') | strcmp(kind, 'out'));
if isempty(ends)
    return
end
cols = unique(rank(ends));
for c = cols
    members = find(rank == c & (strcmp(kind, 'in') | strcmp(kind, 'out')));
    if numel(members) < 2
        continue
    end
    port = zeros(size(members));
    for m = 1:numel(members)
        port(m) = str2double(get_param(handles(members(m)), 'Port'));
        if isnan(port(m))
            port(m) = m;
        end
    end
    [~, s] = sort(port);
    order(members(s)) = 1:numel(members);
end
end

function fitBars(handles, conns, opts)
%FITBARS Set bar width, then height so bar ports meet the lines that feed them.
%   A Mux is 15 wide. Merge and the other bars are 25 wide. Mux, Merge
%   and BusCreator fit their input ports to the source Y of each connected
%   input. An Inport source does not set that span when another source
%   does, so a later Inport can sit on the fitted port. Demux and
%   BusSelector fit their output ports to the destination Y. The block is
%   then moved so the first fitted port sits on its line, which removes
%   those jogs. Height stays at least 25.
bars = {'Mux', 'Merge', 'Demux', 'BusCreator', 'BusSelector'};
for k = 1:numel(handles)
    if ~any(strcmp(get_param(handles(k), 'BlockType'), bars))
        continue
    end
    p = get_param(handles(k), 'Position');
    width = barWidth(handles(k));
    set_param(handles(k), 'Position', [p(1), p(2), p(1) + width, p(4)]);
    bt = get_param(handles(k), 'BlockType');
    ph = get_param(handles(k), 'PortHandles');
    if any(strcmp(bt, {'Demux', 'BusSelector'}))
        ports = ph.Outport;
        target = targetY(ports, conns, true, false);
    else
        ports = ph.Inport;
        target = targetY(ports, conns, false, holdTrunk(ports, conns));
    end
    known = find(~isnan(target));
    if isempty(known)
        continue
    end
    if numel(known) >= 2 && target(known(end)) > target(known(1))
        got = portY(ports(known([1 end])));
        span = got(2) - got(1);
        if span > 0
            p = get_param(handles(k), 'Position');
            height = (p(4) - p(2)) * (target(known(end)) - target(known(1))) / span;
            minH = max(25, 16 * (numel(ports) - 1) + 20);
            height = max(minH, height);
            set_param(handles(k), 'Position', ...
                round([p(1), p(2), p(1) + width, p(2) + height]));
        end
    end
    p = get_param(handles(k), 'Position');
    got = portY(ports(known(1)));
    set_param(handles(k), 'Position', ...
        round(p + (target(known(1)) - got) * [0 1 0 1]));
end
separateBars(handles, opts);
end

function y = targetY(ports, conns, fromOut, skipIn)
%TARGETY Y of the far port of each connection on PORTS, NaN if open.
%   SKIPIN leaves an Inport source unset so the bar span follows the trunk.
y = nan(size(ports));
for k = 1:numel(ports)
    if fromOut
        hit = find([conns.src] == ports(k), 1);
        if ~isempty(hit)
            xy = get_param(conns(hit).dst, 'Position');
            y(k) = xy(2);
        end
    else
        hit = find([conns.dst] == ports(k), 1);
        if ~isempty(hit)
            srcBlk = get_param(get_param(conns(hit).src, 'Parent'), 'Handle');
            if skipIn && strcmp(get_param(srcBlk, 'BlockType'), 'Inport')
                continue
            end
            xy = get_param(conns(hit).src, 'Position');
            y(k) = xy(2);
        end
    end
end
end

function tf = holdTrunk(ports, conns)
%HOLDTRUNK True when a bar has a source that is not an Inport.
tf = false;
nIn = 0;
for k = 1:numel(ports)
    hit = find([conns.dst] == ports(k), 1);
    if isempty(hit)
        continue
    end
    srcBlk = get_param(get_param(conns(hit).src, 'Parent'), 'Handle');
    if strcmp(get_param(srcBlk, 'BlockType'), 'Inport')
        nIn = nIn + 1;
    else
        tf = true;
    end
end
tf = tf && nIn > 0;
end

function alignBarInputs(handles, conns)
%ALIGNBARINPUTS Put a free source level with the bar port it feeds.
%   An Inport, and a Unit Delay whose only reader is the bar, move onto
%   that port so the line runs straight.
bars = {'Mux', 'Merge', 'BusCreator'};
for k = 1:numel(handles)
    if ~any(strcmp(get_param(handles(k), 'BlockType'), bars))
        continue
    end
    ph = get_param(handles(k), 'PortHandles');
    for p = 1:numel(ph.Inport)
        hit = find([conns.dst] == ph.Inport(p), 1);
        if isempty(hit)
            continue
        end
        srcBlk = get_param(get_param(conns(hit).src, 'Parent'), 'Handle');
        bt = get_param(srcBlk, 'BlockType');
        readers = nnz([conns.src] == conns(hit).src);
        if ~(strcmp(bt, 'Inport') || (strcmp(bt, 'UnitDelay') && readers == 1))
            continue
        end
        portY = get_param(ph.Inport(p), 'Position');
        srcY = get_param(conns(hit).src, 'Position');
        box = get_param(srcBlk, 'Position');
        set_param(srcBlk, 'Position', ...
            round(box + (portY(2) - srcY(2)) * [0 1 0 1]));
    end
end
end

function clearBarRows(handles, conns, opts)
%CLEARBARROWS Move a block below a bar when its row would cross that bar.
%   A block left of the bar, not wired to it, drops under the bar. A
%   driver that feeds only that block follows, so the driver line stays
%   straight and the line to the right passes under the bar.
bars = {'Mux', 'Merge', 'Demux', 'BusCreator', 'BusSelector'};
moved = false(1, numel(handles));
for k = 1:numel(handles)
    if ~any(strcmp(get_param(handles(k), 'BlockType'), bars))
        continue
    end
    bp = get_param(handles(k), 'Position');
    for j = 1:numel(handles)
        if j == k || wiredTo(handles(j), handles(k), conns) || ...
                strcmp(get_param(handles(j), 'BlockType'), 'Terminator')
            continue
        end
        p = get_param(handles(j), 'Position');
        if p(1) >= bp(1) || p(4) <= bp(2) || p(2) >= bp(4)
            continue
        end
        top = bp(4) + opts.RowGap;
        set_param(handles(j), 'Position', ...
            round([p(1), top, p(3), top + (p(4) - p(2))]));
        moved(j) = true;
    end
end
for j = find(moved)
    drivers = unique(srcBlocks(handles(j), conns));
    for d = 1:numel(drivers)
        if readersOf(drivers(d), conns) ~= 1
            continue
        end
        sp = get_param(drivers(d), 'Position');
        dp = get_param(handles(j), 'Position');
        srcMid = (sp(2) + sp(4)) / 2;
        dstMid = (dp(2) + dp(4)) / 2;
        set_param(drivers(d), 'Position', ...
            round(sp + (dstMid - srcMid) * [0 1 0 1]));
    end
end
end

function tf = wiredTo(a, b, conns)
%WIREDTO True when blocks A and B share a line.
tf = false;
for c = 1:numel(conns)
    src = get_param(get_param(conns(c).src, 'Parent'), 'Handle');
    dst = get_param(get_param(conns(c).dst, 'Parent'), 'Handle');
    if (src == a && dst == b) || (src == b && dst == a)
        tf = true;
        return
    end
end
end

function src = srcBlocks(dst, conns)
%SRCBLOCKS Handles of blocks that drive DST.
src = zeros(1, 0);
for c = 1:numel(conns)
    parent = get_param(get_param(conns(c).dst, 'Parent'), 'Handle');
    if parent == dst
        src(end+1) = get_param(get_param(conns(c).src, 'Parent'), 'Handle'); %#ok<AGROW>
    end
end
end

function n = readersOf(src, conns)
%READERSOF Number of destinations driven by block SRC.
n = 0;
for c = 1:numel(conns)
    parent = get_param(get_param(conns(c).src, 'Parent'), 'Handle');
    if parent == src
        n = n + 1;
    end
end
end

function separateBars(handles, opts)
%SEPARATEBARS Push overlapping blocks apart after a bar changes height.
n = numel(handles);
box = zeros(n, 4);
for k = 1:n
    box(k, :) = get_param(handles(k), 'Position');
end
[~, order] = sort(box(:, 2));
for a = 1:n
    i = order(a);
    for b = a+1:n
        j = order(b);
        overlapX = box(i, 1) < box(j, 3) && box(j, 1) < box(i, 3);
        if ~overlapX
            continue
        end
        gap = box(i, 4) + opts.RowGap - box(j, 2);
        if gap > 0
            box(j, [2 4]) = box(j, [2 4]) + gap;
            set_param(handles(j), 'Position', round(box(j, :)));
        end
    end
end
end

function clearCorridors(handles, conns, opts)
%CLEARCORRIDORS Move a block down when a level line would run through it.
for pass = 1:4
    moved = false;
    rects = zeros(numel(handles), 4);
    for k = 1:numel(handles)
        rects(k, :) = get_param(handles(k), 'Position');
    end
    for c = 1:numel(conns)
        from = get_param(conns(c).src, 'Position');
        to = get_param(conns(c).dst, 'Position');
        if abs(from(2) - to(2)) > 1
            continue
        end
        srcBlk = get_param(get_param(conns(c).src, 'Parent'), 'Handle');
        dstBlk = get_param(get_param(conns(c).dst, 'Parent'), 'Handle');
        for k = 1:numel(handles)
            if handles(k) == srcBlk || handles(k) == dstBlk
                continue
            end
            if segmentHits(rects(k, :), from, to)
                p = rects(k, :);
                dy = from(2) + 8 - p(2);
                if dy < opts.RowGap
                    dy = opts.RowGap;
                end
                p([2 4]) = p([2 4]) + dy;
                set_param(handles(k), 'Position', round(p));
                rects(k, :) = p;
                moved = true;
            end
        end
    end
    if ~moved
        return
    end
end
end

function clearPaths(handles, conns, opts)
%CLEARPATHS Move a block down when a halfway-jog path would run through it.
for pass = 1:6
    moved = false;
    rects = zeros(numel(handles), 4);
    owners = handles(:);
    for k = 1:numel(handles)
        rects(k, :) = get_param(handles(k), 'Position');
    end
    for c = 1:numel(conns)
        from = get_param(conns(c).src, 'Position');
        to = get_param(conns(c).dst, 'Position');
        srcBlk = get_param(get_param(conns(c).src, 'Parent'), 'Handle');
        dstBlk = get_param(get_param(conns(c).dst, 'Parent'), 'Handle');
        pts = jogPoints(from, to, conns(c).dst);
        for k = 1:numel(handles)
            if owners(k) == srcBlk || owners(k) == dstBlk
                continue
            end
            if pathHits(rects(k, :), owners(k), pts, srcBlk, dstBlk)
                p = rects(k, :);
                p([2 4]) = p([2 4]) + opts.RowGap;
                set_param(handles(k), 'Position', round(p));
                rects(k, :) = p;
                moved = true;
            end
        end
    end
    if ~moved
        return
    end
end
end

function tf = fixedSize(h)
%FIXEDSIZE True for blocks whose styled size must not be grown to straighten.
bt = get_param(h, 'BlockType');
tf = any(strcmp(bt, {'Constant', 'Gain', 'Sum', 'Mux', 'Merge', ...
    'Demux', 'BusCreator', 'BusSelector'}));
end

function order = sinkLongEdges(order, rank, edges)
%SINKLONGEDGES Put blocks fed only from beyond the previous column last.
%   Such a block's line jogs below its column instead of crossing the
%   blocks between, and the line to the adjacent column stays the trunk.
cols = unique(rank);
for i = 2:numel(cols)
    members = find(rank == cols(i));
    late = false(size(members));
    for m = 1:numel(members)
        src = edges(edges(:, 2) == members(m), 1);
        late(m) = ~isempty(src) && ~any(rank(src) == cols(i - 1));
    end
    order(members(late)) = order(members(late)) + numel(members);
end
end

function members = byTarget(members, handles, rank, edges, conns, prev)
%BYTARGET Sort a column by the height its lines come in at, so lines from
%   the previous column cannot cross. A block with no such line keeps its
%   current height; ties keep the given order.
key = zeros(size(members));
for m = 1:numel(members)
    e = find(edges(:, 2) == members(m) & rank(edges(:, 1)).' == prev, 1);
    if isempty(e)
        p = get_param(handles(members(m)), 'Position');
        key(m) = (p(2) + p(4)) / 2;
    else
        xy = get_param(conns(e).src, 'Position');
        key(m) = xy(2);
    end
end
[~, s] = sort(key);
members = members(s);
end

function showAllNames(sys, handles)
%SHOWALLNAMES Display every block name, including automatic In/Out names.
mdl = bdroot(sys);
try
    set_param(mdl, 'HideAutomaticNames', 'off');
catch
end
for k = 1:numel(handles)
    set_param(handles(k), 'ShowName', 'on');
    try
        set_param(handles(k), 'HideAutomaticName', 'off');
    catch
    end
end
end

function styleBlocks(handles)
%STYLEBLOCKS Apply house sizes before placement.
%   Constant and Gain: height 25, width grown so the value shows in full.
%   Sum, 2 inputs: round 25x25. Sum, 4+ inputs: rectangular.
%   Mux: width 15. Merge, Demux, BusCreator, BusSelector: width 25.
%   SubSystem and MATLABSystem: grown to fit labels and icon text.
%   Each block keeps its left edge and vertical centre and shows its name.
for k = 1:numel(handles)
    h = handles(k);
    set_param(h, 'ShowName', 'on');
    switch get_param(h, 'BlockType')
        case 'Constant'
            fitText(h, get_param(h, 'Value'));
        case 'Gain'
            fitText(h, get_param(h, 'Gain'));
        case 'Sum'
            styleSum(h);
        case {'Mux', 'Merge', 'Demux', 'BusCreator', 'BusSelector'}
            fitBar(h);
        case 'SubSystem'
            fitPorts(h);
        case 'MATLABSystem'
            fitSystem(h);
    end
end
end

function fitText(h, text)
%FITTEXT Height 25, width grown so TEXT fits on the icon.
fontSize = get_param(h, 'FontSize');
if fontSize <= 0
    fontSize = 10;
end
width = max(25, ceil(0.65 * fontSize * strlength(text)) + 20);
placeCentred(h, width, 25);
end

function styleSum(h)
%STYLESUM Round 25x25 for 2 inputs, rectangular for more than 3.
signs = erase(get_param(h, 'Inputs'), '|');
count = str2double(signs);
if ~isnan(count)
    signs = repmat('+', 1, count);
end
if strlength(signs) == 2
    set_param(h, 'IconShape', 'round', 'Inputs', ['|' char(signs)]);
    placeCentred(h, 25, 25);
elseif strlength(signs) > 3
    set_param(h, 'IconShape', 'rectangular', 'Inputs', char(signs));
end
end

function fitBar(h)
%FITBAR Mux width 15, other bars 25; height is left for fitBars.
p = get_param(h, 'Position');
height = max(25, p(4) - p(2));
centre = (p(2) + p(4)) / 2;
width = barWidth(h);
set_param(h, 'Position', round([p(1), centre - height / 2, ...
    p(1) + width, centre + height / 2]));
end

function width = barWidth(h)
%BARWIDTH Mux is at most 15 wide; the other bars are 25.
if strcmp(get_param(h, 'BlockType'), 'Mux')
    width = 15;
else
    width = 25;
end
end

function placeCentred(h, width, height)
%PLACECENTRED Keep the left edge and vertical centre, set WIDTH and HEIGHT.
p = get_param(h, 'Position');
centre = (p(2) + p(4)) / 2;
set_param(h, 'Position', round([p(1), centre - height / 2, ...
    p(1) + width, centre + height / 2]));
end

function fitPorts(h)
%FITPORTS Size a subsystem so port labels and icon text do not overlap.
sys = getfullname(h);
ins = find_system(sys, 'SearchDepth', 1, 'LookUnderMasks', 'all', ...
    'FollowLinks', 'on', 'BlockType', 'Inport');
outs = find_system(sys, 'SearchDepth', 1, 'LookUnderMasks', 'all', ...
    'FollowLinks', 'on', 'BlockType', 'Outport');
inText = longest(blockNames(ins));
outText = longest(blockNames(outs));
iconText = 0;
iconExtra = 0;
if strcmp(get_param(h, 'SFBlockType'), 'MATLAB Function')
    chart = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', sys);
    if ~isempty(chart)
        tok = regexp(chart.Script, ...
            'function\s+(?:\[?[\w,\s]*\]?\s*=\s*)?(\w+)', 'tokens', 'once');
        if ~isempty(tok)
            iconText = strlength(tok{1});
        end
    end
    iconExtra = 20;
end
fitBox(h, inText, outText, iconText, iconExtra, 1, ...
    max(numel(ins), numel(outs)), false);
end

function fitSystem(h)
%FITSYSTEM Size a System object block from its layoutText.
try
    obj = feval(get_param(h, 'System'));
catch
    return
end
if ~ismethod(obj, 'layoutText')
    return
end
names = fieldnames(get_param(h, 'DialogParameters'));
for k = 1:numel(names)
    % Evaluate first: a numeric property would accept the raw text as
    % character codes. Text that does not evaluate is a dropdown label.
    value = get_param(h, names{k});
    try
        obj.(names{k}) = slResolve(value, h);
    catch
        try
            obj.(names{k}) = value;
        catch
        end
    end
end
t = obj.layoutText();
side = max(longest(t.inputs), longest(t.outputs));
fitBox(h, side, side, longest(t.icon), 0, numel(t.icon), ...
    max(numel(t.inputs), numel(t.outputs)), true);
end

function fitBox(h, inText, outText, iconText, iconExtra, iconLines, nPorts, exact)
%FITBOX Size a block so labels and icon text sit side by side.
fontSize = get_param(h, 'FontSize');
if fontSize <= 0
    fontSize = 10;
end
glyph = 0.65 * fontSize;
width = ceil(glyph * (inText + outText + iconText)) + iconExtra + 50;
height = max(50 * max(nPorts, 1), ceil(1.4 * fontSize * iconLines) + 20);
p = get_param(h, 'Position');
centre = (p(2) + p(4)) / 2;
if ~exact
    width = max(width, p(3) - p(1));
    height = max(height, p(4) - p(2));
end
set_param(h, 'Position', round([p(1), centre - height / 2, ...
    p(1) + width, centre + height / 2]));
end

function n = longest(names)
%LONGEST Length of the longest name, 0 for none.
names = string(names);
if isempty(names)
    n = 0;
else
    n = max(strlength(names));
end
end

function names = blockNames(blocks)
%BLOCKNAMES Names of BLOCKS, empty for none.
names = strings(1, 0);
for k = 1:numel(blocks)
    names(k) = get_param(blocks{k}, 'Name');
end
end

