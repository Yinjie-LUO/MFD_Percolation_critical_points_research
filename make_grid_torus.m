function make_grid_torus(NUM_GRID, varargin)
% Add torus wrap-around links to SUMO plain XML files.
% 
% IMPORTANT: Require its lower-left node to be at (0,0), TAZ centers are defined relative to this origin.
%
% This function is intended for a SUMO grid network that has already been
% split into plain XML files by netconvert, for example:
%
%   netconvert -s grid.net.xml --plain-output-prefix grid_plain
%
% It reads the plain files with prefix inPrefix:
%
%   <inPrefix>.nod.xml   node coordinates and node IDs
%   <inPrefix>.edg.xml   original directed edges
%   <inPrefix>.con.xml   original connections, not reused directly
%
% It writes a new set of plain files with prefix outPrefix:
%
%   <outPrefix>.nod.xml  copied from the input node file
%   <outPrefix>.edg.xml  original edges plus torus wrap-around edges
%   <outPrefix>.con.xml  rebuilt connections based on the final topology
%
% For a 3 by 3 grid with nodes A0..C2, the added directed edges are:
%
%   Horizontal wrap edges:
%       A0 <-> C0
%       A1 <-> C1
%       A2 <-> C2
%
%   Vertical wrap edges:
%       A0 <-> An
%       B0 <-> Bn
%       C0 <-> Cn
%
% This means 6 bidirectional links, i.e. 12 directed SUMO edges.
%
% Example:
%
%   make_grid_torus(51, 'numLanes', 2, 'speed', 13.89, 'includeUTurns', true);
%
% Then rebuild the final SUMO network:
%
%   netconvert -n torus.nod.xml -e torus.edg.xml -x torus.con.xml -o torus.net.xml --tls.guess true --tls.rebuild true
%%
% Optional name-value arguments:
%
%   'wrapLength'     Optional validation value for the compiled wrap-lane length.
%                    The actual value is always copied from grid.net.xml to preserve homogeneity.
%
%   'wrapShapeStub'  Length of the first and last geometry segments that define
%                    the periodic travel direction. Default: one grid spacing.
%
%   'wrapShapeMode'  Visualization mode for wrap edges:
%                    'overlap'  = wraps of the same orientation share one outer corridor (default);
%                    'separate' = each bidirectional wrap pair uses an independent outer corridor;
%                                 horizontal and vertical pairs use globally unique radii;
%                                 the two directions stay together and each next pair adds 20 m.
%
%   'numLanes'       Number of lanes for each wrap edge. If empty, the value
%                    is copied from the first existing edge in the input
%                    edge file. Default: 2.
%
%   'speed'          Speed for each wrap edge in m/s. If empty, the value is
%                    copied from the first existing edge in the input edge
%                    file. Default: 13.89.
%
%   'priority'       Priority for each wrap edge. If empty, the value is
%                    copied from the first existing edge. Default: [].
%
%   'includeUTurns'  If true, each incoming edge at a node connects to every
%                    outgoing edge, including the exact reverse edge. If
%                    false, exact reverse moves are skipped. Default: true.
%
% Important note:
%   This function edits the plain .edg.xml and .con.xml files, not the final
%   compiled .net.xml file. netconvert should be run after this function so
%   that SUMO can rebuild junctions, internal lanes, requests, and other
%   network details consistently.



%% ------------------------------------------------------------------------
% 1. Parse input arguments
% -------------------------------------------------------------------------

p = inputParser;

% Required grid size.
% It must be a positive integer scalar, e.g., 3, 21, 51.
p.addRequired('NUM_GRID', @(x) isnumeric(x) && isscalar(x) && x > 0 && x == round(x));

% Optional name-value arguments.
p.addParameter('NET_TYPE', 'torus', @(x) ischar(x) || isstring(x));     % torus or torus_xxx
p.addParameter('wrapLength',    [],         @(x) isempty(x) || (isnumeric(x) && isscalar(x) && x > 0));
p.addParameter('wrapShapeStub', [],         @(x) isempty(x) || (isnumeric(x) && isscalar(x) && x > 0));
p.addParameter('wrapShapeMode', 'overlap',  @(x) (ischar(x) || (isstring(x) && isscalar(x))) && ...
    any(strcmpi(char(x), {'overlap', 'separate'})));        % 'separate' = each wrap pair uses an independent outer corridor
p.addParameter('numLanes',      2,          @(x) isempty(x) || (isnumeric(x) && isscalar(x) && x >= 1));
p.addParameter('speed',         13.89,      @(x) isempty(x) || (isnumeric(x) && isscalar(x) && x > 0));
p.addParameter('priority', -1, @(x) isempty(x) || (isnumeric(x) && isscalar(x)) || ischar(x) || isstring(x));
p.addParameter('includeUTurns', true,       @(x) (islogical(x) || isnumeric(x)) && isscalar(x));

p.addParameter('HPC_proj_folder', '/scratch/yl11109/Perco_MFD', @(x) ischar(x) || isstring(x));
p.addParameter('Win_proj_folder', 'C:/Users/YinjieLuo/Desktop/2025_0924_Percolation_MFD/sumo_proj', ...
    @(x) ischar(x) || isstring(x));                                     % project folder on Windows


% Parse NUM_GRID plus optional name-value arguments.
p.parse(NUM_GRID, varargin{:});

% Store parsed values in local variables.
NUM_GRID = p.Results.NUM_GRID;

NET_TYPE = char(p.Results.NET_TYPE);

wrapLengthOpt  = p.Results.wrapLength;
wrapShapeStub  = p.Results.wrapShapeStub;
wrapShapeMode  = lower(char(p.Results.wrapShapeMode));
numLanesOpt    = p.Results.numLanes;
speedOpt       = p.Results.speed;
priorityOpt    = p.Results.priority;
includeUTurns  = logical(p.Results.includeUTurns);
HPC_proj_folder = p.Results.HPC_proj_folder;
Win_proj_folder = p.Results.Win_proj_folder;


%% ------------------------------------------------------------------------
% 2. Build input and output file names
% -------------------------------------------------------------------------
% Example:
%   NUM_GRID = 51
%   input files:  51_grid.*
%   output files: 51_torus.*


% Path for Win / HPC
currPath = pwd;
if contains(currPath, 'yl11109')
    DEVICE = 'HPC';
    proj_folder = HPC_proj_folder;
elseif ispc
    DEVICE = 'Win';
    proj_folder = Win_proj_folder;
else
    error('Unknown device!');
end

net_folder = sprintf('%d_%s', NUM_GRID, NET_TYPE);           % 10_torus or 10_torus_xxx

% Full input/output paths
nodIn = fullfile(proj_folder, net_folder, 'grid.nod.xml');
edgIn = fullfile(proj_folder, net_folder, 'grid.edg.xml');
conIn = fullfile(proj_folder, net_folder, 'grid.con.xml');
netIn = fullfile(proj_folder, net_folder, 'grid.net.xml');

nodOut = fullfile(proj_folder, net_folder, 'torus.nod.xml');
edgOut = fullfile(proj_folder, net_folder, 'torus.edg.xml');
conOut = fullfile(proj_folder, net_folder, 'torus.con.xml');



% The original connection file is intentionally not parsed. Once new torus
% edges are added, it is safer to rebuild all connections from the final
% edge topology instead of trying to patch only the boundary junctions.

%% ------------------------------------------------------------------------
% 3. Read nodes and extract coordinates
% -------------------------------------------------------------------------
% The node file gives the real grid nodes and their coordinates. Boundary
% nodes are detected from min/max x and min/max y coordinates, so the code
% does not depend on a specific node ID pattern such as A0, B1, C2.

fprintf('Reading nodes: %s\n\n', nodIn);
nodDoc = xmlread(nodIn);
nodeRoot = nodDoc.getDocumentElement();
nodeList = nodeRoot.getElementsByTagName('node');

nodeIds = {};
nodeX = [];
nodeY = [];

% Loop over all <node> elements and store ID, x coordinate, and y coordinate.
for k = 0:nodeList.getLength()-1
    n = nodeList.item(k);
    nodeIds{end+1,1} = char(n.getAttribute('id'));
    nodeX(end+1,1) = str2double(char(n.getAttribute('x')));
    nodeY(end+1,1) = str2double(char(n.getAttribute('y')));
end

if isempty(nodeIds)
    error('No <node> elements found in %s.', nodIn);
end

%% ------------------------------------------------------------------------
% 4. Detect grid boundaries and create a coordinate-to-node lookup map
% -------------------------------------------------------------------------
% xs and ys contain all unique grid coordinates. For a 3 by 3 grid, these
% are typically [0, 100, 200] in both directions. The torus connections are
% created between xMin and xMax at each row, and between yMin and yMax at
% each column.

xs = unique(round(nodeX, 6));
ys = unique(round(nodeY, 6));

xMin = min(xs);
xMax = max(xs);
yMin = min(ys);
yMax = max(ys);

% Preserve the input grid coordinates. Require its lower-left node to be at (0,0);
% TAZ centers are defined relative to this origin.
if abs(xMin)>1e-6 || abs(yMin)>1e-6
    error('Expected the lower-left node at (0,0), but found (%.6f, %.6f).',xMin,yMin);
end

% Use rounded coordinates as map keys to avoid tiny floating-point string
% differences, for example 100.000000 versus 99.999999999.
posKey = @(x,y) sprintf('%.6f_%.6f', round(x,6), round(y,6));

% posMap maps a coordinate key such as "0.000000_100.000000" to a node ID
% such as "A1". This allows the wrap logic to find boundary nodes by position.
posMap = containers.Map('KeyType', 'char', 'ValueType', 'char');
nodeCoordMap = containers.Map('KeyType', 'char', 'ValueType', 'any');
for k = 1:numel(nodeIds)
    posMap(posKey(nodeX(k), nodeY(k))) = nodeIds{k};
    nodeCoordMap(nodeIds{k}) = [nodeX(k), nodeY(k)];
end

fprintf('Detected grid extent: x = [%.2f, %.2f], y = [%.2f, %.2f]\n\n', xMin, xMax, yMin, yMax);

gridDiffs = [diff(xs); diff(ys)];
gridDiffs = gridDiffs(gridDiffs > 1e-9);
if isempty(gridDiffs)
    error('Cannot infer grid spacing from %s.', nodIn);
end
gridSpacing = min(gridDiffs);
if isempty(wrapShapeStub)
    wrapShapeStub = gridSpacing;
end
wrapShapeSpacing = 20;  % Distance in metres between wrap corridors in 'separate' mode.

%% ------------------------------------------------------------------------
% 5. Read edges and infer default attributes for new wrap edges
% -------------------------------------------------------------------------
% The new wrap edges should look like the original grid edges. If numLanes,
% speed, or priority is not explicitly provided, the value is copied from
% the first existing edge in the input .edg.xml file.

fprintf('Reading edges: %s\n\n', edgIn);
edgDoc = xmlread(edgIn);
edgRoot = edgDoc.getDocumentElement();
edgeList0 = edgRoot.getElementsByTagName('edge');

if edgeList0.getLength() == 0
    error('No <edge> elements found in %s.', edgIn);
end

templateEdge = edgeList0.item(0);

% Use the compiled base grid as the authoritative source of the usable lane length.
% For a 100 m, two-lane grid this is normally 79.2 m after junction clipping.
referenceLength = read_reference_lane_length(netIn);
if isnan(referenceLength)
    referenceLength = infer_plain_edge_length(edgeList0);
end
if isnan(referenceLength)
    error('Cannot infer the ordinary lane length. Supply a valid grid.net.xml before building the torus.');
end

if ~isempty(wrapLengthOpt) && abs(wrapLengthOpt - referenceLength) > 1e-6
    warning('Ignoring wrapLength %.6g m; homogeneous wrap edges require %.6g m from grid.net.xml.', ...
        wrapLengthOpt, referenceLength);
end
wrapLength = referenceLength;
fprintf('Using homogeneous wrap-lane length: %.6f m\n\n', wrapLength);

% Determine the lane count for new wrap edges.
if isempty(numLanesOpt)
    numLanes = str2double(char(templateEdge.getAttribute('numLanes')));
else
    numLanes = numLanesOpt;
end
if isnan(numLanes) || numLanes < 1
    numLanes = 1;
end
numLanes = round(numLanes);

% Determine the speed for new wrap edges.
if isempty(speedOpt)
    speedStr0 = char(templateEdge.getAttribute('speed'));
    speed = str2double(speedStr0);
else
    speed = speedOpt;
end
if isnan(speed) || speed <= 0
    speed = 13.89;
end

% Determine the priority for new wrap edges.
if isempty(priorityOpt)
    priority = char(templateEdge.getAttribute('priority'));
    if isempty(priority)
        priority = '-1';
    end
else
    priority = char(string(priorityOpt));
end

% Remove geometry inherited from the original three-leg boundary junctions.
% netconvert will rebuild every ordinary grid edge against the new four-leg junction shapes.
for k = 0:edgeList0.getLength()-1
    e = edgeList0.item(k);
    if e.hasAttribute('shape')
        e.removeAttribute('shape');
    end
    if e.hasAttribute('length')
        e.removeAttribute('length');
    end

    laneList = e.getElementsByTagName('lane');
    for ln = 0:laneList.getLength()-1
        lane = laneList.item(ln);
        if lane.hasAttribute('shape')
            lane.removeAttribute('shape');
        end
        if lane.hasAttribute('length')
            lane.removeAttribute('length');
        end
    end
end

%% ------------------------------------------------------------------------
% 6. Collect existing edge IDs to avoid duplicate wrap edges
% -------------------------------------------------------------------------
% If the function is accidentally run twice on the same edge file, this map
% prevents adding the same wrap edge IDs again.

existingIds = containers.Map('KeyType', 'char', 'ValueType', 'logical');
for k = 0:edgeList0.getLength()-1
    e = edgeList0.item(k);
    existingIds(char(e.getAttribute('id'))) = true;
end

%% ------------------------------------------------------------------------
% 7. Build the torus wrap edge list
% -------------------------------------------------------------------------
% Horizontal wrap:
%   For every row y, connect the left-boundary node at xMin to the
%   right-boundary node at xMax in both directions.
%
% Vertical wrap:
%   For every column x, connect the bottom-boundary node at yMin to the
%   top-boundary node at yMax in both directions.
%
% The helper function addWrapPair() creates two directed edges for each
% boundary pair: a -> b and b -> a.

wrapEdges = {};

% Add left-right wrap pairs for each row.
for iy = 1:numel(ys)
    y = ys(iy);
    leftKey  = posKey(xMin, y);
    rightKey = posKey(xMax, y);

    if isKey(posMap, leftKey) && isKey(posMap, rightKey)
        leftId = posMap(leftKey);
        rightId = posMap(rightKey);
        wrapEdges = addWrapPair(wrapEdges, leftId, rightId, [-1, 0], [1, 0], iy);
    else
        warning('Skipping horizontal wrap at y = %.6f because a boundary node is missing.', y);
    end
end

% Add bottom-top wrap pairs for each column.
for ix = 1:numel(xs)
    x = xs(ix);
    bottomKey = posKey(x, yMin);
    topKey    = posKey(x, yMax);

    if isKey(posMap, bottomKey) && isKey(posMap, topKey)
        bottomId = posMap(bottomKey);
        topId = posMap(topKey);
        corridorIndex = numel(ys) + ix;
        wrapEdges = addWrapPair(wrapEdges, bottomId, topId, [0, -1], [0, 1], corridorIndex);
    else
        warning('Skipping vertical wrap at x = %.6f because a boundary node is missing.', x);
    end
end

%% ------------------------------------------------------------------------
% 8. Append missing wrap edges to the output edge XML document
% -------------------------------------------------------------------------
% Each wrap edge receives the same effective length as an ordinary grid edge.
% Its custom shape has the correct periodic travel direction at both endpoints,
% allowing netconvert to rebuild homogeneous internal lanes and turn directions.

addedEdges = 0;

for k = 1:numel(wrapEdges)
    w = wrapEdges{k};

    % Skip an edge if the same ID already exists.
    if isKey(existingIds, w.id)
        fprintf('Edge already exists, skipping: %s\n', w.id);
        continue;
    end

    % Create one <edge> element for the directed wrap edge.
    e = edgDoc.createElement('edge');
    e.setAttribute('id', w.id);
    e.setAttribute('from', w.from);
    e.setAttribute('to', w.to);
    e.setAttribute('priority', priority);
    e.setAttribute('numLanes', sprintf('%d', numLanes));
    e.setAttribute('speed', sprintf('%.2f', speed));
    e.setAttribute('length', sprintf('%.2f', wrapLength));
    e.setAttribute('spreadType', 'right');

    fromXY = nodeCoordMap(w.from);
    toXY = nodeCoordMap(w.to);
    wrapShape = build_wrap_shape(fromXY, toXY, w.travelVector, wrapShapeStub, [xMin, xMax, yMin, yMax], ...
        wrapShapeMode, w.corridorIndex, wrapShapeSpacing);
    e.setAttribute('shape', wrapShape);

    % Append the new edge before writing the output .edg.xml file.
    edgRoot.appendChild(e);

    existingIds(w.id) = true;
    addedEdges = addedEdges + 1;
end

fprintf('Writing edges: %s  (%d new wrap edges added)\n\n', edgOut, addedEdges);
xmlwrite(edgOut, edgDoc);

%% ------------------------------------------------------------------------
% 9. Re-read the final edge file and build an edge table
% -------------------------------------------------------------------------
% The connection file should be generated from the final topology, including
% both original and newly added wrap edges. Each edge record stores:
%   id       edge ID
%   from     upstream node ID
%   to       downstream node ID
%   numLanes lane count

edgDocFinal = xmlread(edgOut);
edgRootFinal = edgDocFinal.getDocumentElement();
edgeList = edgRootFinal.getElementsByTagName('edge');

edges = struct('id', {}, 'from', {}, 'to', {}, 'numLanes', {});

for k = 0:edgeList.getLength()-1
    e = edgeList.item(k);
    eid = char(e.getAttribute('id'));

    % Plain edge files normally do not contain internal edges, but this
    % guard keeps the code safe if an internal edge appears for any reason.
    if startsWith(eid, ':')
        continue;
    end

    nL = str2double(char(e.getAttribute('numLanes')));
    if isnan(nL) || nL < 1
        nL = 1;
    end

    edges(end+1).id = eid;
    edges(end).from = char(e.getAttribute('from'));
    edges(end).to = char(e.getAttribute('to'));
    edges(end).numLanes = round(nL);
end

%% ------------------------------------------------------------------------
% 10. Create a new connection XML document
% -------------------------------------------------------------------------
% A connection is added whenever an incoming edge ends at a node and an
% outgoing edge starts from the same node. This makes boundary nodes use the
% new torus links just like normal grid links.

conDoc = com.mathworks.xml.XMLUtils.createDocument('connections');
conRoot = conDoc.getDocumentElement();
conRoot.setAttribute('version', '1.20');
conRoot.setAttribute('xmlns:xsi', 'http://www.w3.org/2001/XMLSchema-instance');
conRoot.setAttribute('xsi:noNamespaceSchemaLocation', 'http://sumo.dlr.de/xsd/connections_file.xsd');

nConnections = 0;

% Loop over nodes. For each node, find all incoming and outgoing edges.
for nIdx = 1:numel(nodeIds)
    nodeId = nodeIds{nIdx};

    inIdx = find(strcmp({edges.to}, nodeId));
    outIdx = find(strcmp({edges.from}, nodeId));

    % Connect every incoming edge to every outgoing edge at this node.
    for ii = 1:numel(inIdx)
        eIn = edges(inIdx(ii));

        for oo = 1:numel(outIdx)
            eOut = edges(outIdx(oo));

            % An exact reverse move means eIn is a->b and eOut is b->a.
            % Set includeUTurns=false if those movements should be removed.
            isReverseMove = strcmp(eIn.from, eOut.to) && strcmp(eIn.to, eOut.from);
            if ~includeUTurns && isReverseMove
                continue;
            end

            % For multi-lane edges, connect lane 0 to lane 0, lane 1 to
            % lane 1, etc. If lane counts differ, only connect the common
            % lane indices.
            nLaneConn = min(eIn.numLanes, eOut.numLanes);

            for ln = 0:nLaneConn-1
                c = conDoc.createElement('connection');
                c.setAttribute('from', eIn.id);
                c.setAttribute('to', eOut.id);
                c.setAttribute('fromLane', sprintf('%d', ln));
                c.setAttribute('toLane', sprintf('%d', ln));
                conRoot.appendChild(c);

                nConnections = nConnections + 1;
            end
        end
    end
end

fprintf('Writing connections: %s  (%d connections)\n\n', conOut, nConnections);
xmlwrite(conOut, conDoc);


%% ------------------------------------------------------------------------
% 11. Nodes (.nod.xml)
% -------------------------------------------------------------------------
% Keep every node's original x and y coordinates so the network remains aligned with the generated TAZs.
% Only wrap-edge shapes may extend beyond the network bounds or use negative coordinates.
for k = 0:nodeList.getLength()-1
    n = nodeList.item(k);
    nodeId = char(n.getAttribute('id'));
    n.setAttribute('type', 'traffic_light');
    n.setAttribute('tl', nodeId);
    if n.hasAttribute('shape')
        n.removeAttribute('shape');
    end
    if n.hasAttribute('fringe')
        n.removeAttribute('fringe');
    end
end
xmlwrite(nodOut, nodDoc);
fprintf('Written traffic-light nodes: %s\n\n', nodOut);


end



%% ========================================================================
% Local helper functions
% ========================================================================


function wrapEdges = addWrapPair(wrapEdges, a, b, directionAB, directionBA, pairIndex)
% Add two directed wrap edges between two boundary nodes.
%
% SUMO roads are directed. A bidirectional road is represented by two edge
% elements. This helper creates deterministic edge IDs:
%
%   wrap_A0_C0 for A0 -> C0
%   wrap_C0_A0 for C0 -> A0

% The two opposite directions share one centerline. With spreadType="right",
% SUMO places their lanes on opposite sides so they form one bidirectional road.
wrapEdges{end+1} = struct('id', sprintf('wrap_%s_%s', a, b), 'from', a, 'to', b, ...
    'travelVector', directionAB, 'corridorIndex', pairIndex);
wrapEdges{end+1} = struct('id', sprintf('wrap_%s_%s', b, a), 'from', b, 'to', a, ...
    'travelVector', directionBA, 'corridorIndex', pairIndex);
end



%% ========================================================================



function shapeText = build_wrap_shape(fromXY, toXY, travelVector, stubLength, bounds, shapeMode, corridorIndex, spacing)
% Give the wrap edge the intended periodic direction at both junctions.
% In 'separate' mode, every bidirectional wrap pair receives its own corridor.

travelVector = travelVector / norm(travelVector);
outerDistance = stubLength;
if strcmp(shapeMode, 'separate')
    outerDistance = stubLength + (corridorIndex - 1) * spacing;
end

% Move both endpoint stubs and the outer corridor to the same independent radius.
firstOuterPoint = fromXY + outerDistance * travelVector;
lastOuterPoint = toXY - outerDistance * travelVector;

if abs(travelVector(1)) > 0.5
    corridorCoordinate = bounds(3) - outerDistance;
    shapePoints = [fromXY; firstOuterPoint; firstOuterPoint(1), corridorCoordinate; ...
        lastOuterPoint(1), corridorCoordinate; lastOuterPoint; toXY];
else
    corridorCoordinate = bounds(1) - outerDistance;
    shapePoints = [fromXY; firstOuterPoint; corridorCoordinate, firstOuterPoint(2); ...
        corridorCoordinate, lastOuterPoint(2); lastOuterPoint; toXY];
end

pointText = arrayfun(@(i) sprintf('%.6f,%.6f', shapePoints(i,1), shapePoints(i,2)), ...
    1:size(shapePoints,1), 'UniformOutput', false);
shapeText = strjoin(pointText, ' ');
end



%% ========================================================================



function referenceLength = read_reference_lane_length(netFile)
% Read the median length of all ordinary lanes from the compiled base grid.

referenceLength = NaN;
if ~isfile(netFile)
    return;
end

netDoc = xmlread(netFile);
netRoot = netDoc.getDocumentElement();
edgeList = netRoot.getElementsByTagName('edge');
laneLengths = [];

for k = 0:edgeList.getLength()-1
    edge = edgeList.item(k);
    edgeId = char(edge.getAttribute('id'));
    edgeFunction = char(edge.getAttribute('function'));
    if startsWith(edgeId, ':') || strcmp(edgeFunction, 'internal') || startsWith(edgeId, 'wrap_')
        continue;
    end

    laneList = edge.getElementsByTagName('lane');
    for ln = 0:laneList.getLength()-1
        laneLength = str2double(char(laneList.item(ln).getAttribute('length')));
        if isfinite(laneLength) && laneLength > 0
            laneLengths(end+1,1) = laneLength; %#ok<AGROW>
        end
    end
end

if ~isempty(laneLengths)
    referenceLength = median(laneLengths);
end
end



%% ========================================================================



function referenceLength = infer_plain_edge_length(edgeList)
% Fallback for plain files that retain explicit lengths or clipped shapes.

candidateLengths = [];

for k = 0:edgeList.getLength()-1
    edge = edgeList.item(k);
    edgeId = char(edge.getAttribute('id'));
    if startsWith(edgeId, ':') || startsWith(edgeId, 'wrap_')
        continue;
    end

    edgeLength = str2double(char(edge.getAttribute('length')));
    if isfinite(edgeLength) && edgeLength > 0
        candidateLengths(end+1,1) = edgeLength; %#ok<AGROW>
    end

    laneList = edge.getElementsByTagName('lane');
    for ln = 0:laneList.getLength()-1
        lane = laneList.item(ln);
        laneLength = str2double(char(lane.getAttribute('length')));
        if isfinite(laneLength) && laneLength > 0
            candidateLengths(end+1,1) = laneLength; %#ok<AGROW>
        end
    end
end

if isempty(candidateLengths)
    referenceLength = NaN;
else
    referenceLength = median(candidateLengths);
end
end