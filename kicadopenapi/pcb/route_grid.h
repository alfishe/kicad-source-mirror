#pragma once

#include <geometry/shape_segment.h>
#include <layer_ids.h>
#include <math/box2.h>
#include <math/vector2d.h>

#include <array>
#include <atomic>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

class BOARD;
class BOARD_CONNECTED_ITEM;
struct GRID_TIMELINE;

/// @brief A net to join on the grid: its ends (pads, tracks, vias of the net) and its sizes
struct GRID_NET
{
    int                                netCode = 0;
    std::vector<BOARD_CONNECTED_ITEM*> ends;
    std::vector<std::optional<VECTOR2I>> endAt;   ///< per end (when given): a track joined at this point of it only
    int                                width = 0;
    int                                clearance = 0;
    int                                viaDiameter = 0;   ///< 0: no vias for this net
    int                                viaDrill = 0;
    int                                group = -1;   ///< bundle: routed first, along its other members
    int                                rank = 0;     ///< member order within the bundle
};

/// @brief Where each variant is while the variants run
struct GRID_VARIANT_PROGRESS
{
    std::string name;
    std::string stage;      ///< rounds, legalise, short_again, fewer_vias, pull_tight, done, abandoned
    int         round = 0;
    int         crowded = 0;
    int         net = 0;    ///< nets taken in this stage (of nets)
    int         nets = 0;
    int64_t     expanded = 0;
    bool        held = false;   ///< waiting in a paused job for the next job_step
    uint64_t    step = 0;       ///< the last job_step this variant went on for
};

/// @brief How one variant searches: net order, layer directions, negotiation schedule, A* weight
struct GRID_STRATEGY
{
    std::string order = "short_first";   ///< short_first, fine_first, long_first
    std::string directions;              ///< "" any, "hv", "vh" (per layer from the first)
    float       pfStart = 1.0f;
    float       pfGrowth = 1.6f;
    float       astar = 1.2f;
    int         schedule = 0;            ///< 0 fixed, 1 adaptive growth, 2 adaptive + history on cells fought over again
    float       histDecay = 1.0f;        ///< history of places not fought over in a round is multiplied by this; 1 kept
    int         recent = 0;              ///< rounds: a net is routed again through history this recent only; 0 any history

    std::string Name() const;
};

struct GRID_PARAMS
{
    std::vector<PCB_LAYER_ID> layers;          ///< routing layers
    int                       cell = 0;        ///< 0: from the finest class
    bool                      coarse = false;  ///< cell 0: half the finest class's track pitch (rounded up), not a third (the global stage)
    float                     raceWait = 0.25f; ///< once the first variant is done, the others' time left: this share of its time (raceWaitMinS at least)
    float                     raceWaitMinS = 2.0f; ///< the least time left the others once the first variant is done (seconds)
    bool                      raceByWork = false; ///< the race counted in work (states expanded), not time: the same winner under any load
    double                    raceWorkPerS = 3e6; ///< raceByWork: states a second, raceWaitMinS in work
    int                       variants = 0;    ///< 0: half the cores, up to the built-ins, as many as the memory allows
    int64_t                   memoryBudget = 0; ///< bytes the lanes may take; 0: half the memory available now
    int                       maxRounds = 40;
    int                       viaKeepOut = 0;  ///< only the chip's own nets' vias this far around it while routing; 0 none

    /// @brief Ways out of pads of nets outside the call kept open: copper of the pad's net to the others
    struct KEEP_OPEN
    {
        PCB_LAYER_ID  layer;
        SHAPE_SEGMENT shape;
        int           netCode;
    };

    std::vector<KEEP_OPEN>    keepOpen;
    int                       viaAway = 0;     ///< a via nearer a chip's pads than this costs more, the nearer the more; 0 none
    int                       viaAwayCost = 0; ///< at the pads: as much as this length of track
    int                       viaCost = 0;     ///< a via costs as much as this length of track (KopenapiViaCostMm); 0: 2 mm
    int                       viaNearHole = 0; ///< a via nearer a through hole of its own net than this costs more; 0 none
    int                       viaNearHoleCost = 0; ///< at the hole: as much as this length of track
    float                     rowsCost = 1.0f; ///< cost factor of a cell between the two pin rows of a connector; 1 none
    float                     bodyCost = 1.0f; ///< cost factor of a cell inside a fine-pitch package's ring of pins; 1 none
    float                     hug = 1.0f;      ///< cost factor of a cell beside the copper of the net's own bundle; 1 none
    float                     corridorCost = 1.0f; ///< cost factor of a cell off the net's coarse route (GridCapacity over the same map, a tile either side); 1 none
    int                       corridorRounds = 100; ///< rounds of those coarse routes
    std::vector<std::pair<int, std::vector<std::array<int, 3>>>> capacityPaths; ///< coarse routes given, not searched: net code, tiles [layer, x, y]
    std::array<int, 4>        capacityProbe{ -1, 0, 0, 0 }; ///< a side to report cell by cell: layer, tile x, tile y, 1 east / 0 south
    bool                      capacityLast = false; ///< coarse routes: answer the last round, not the best
    bool                      capacityRepair = true; ///< after the negotiation: keep the short moves (another layer over a conflict, a fresh route) that lower the exact total
    std::string               capacityDirections = "hv"; ///< coarse routes: "" any, "hv" / "vh" a direction per layer from the first
    float                     boundDetour = 0; ///< a search steps only where a way from an end left to a pad of the tree could stay within this times their distance + boundSlack (pcb_route's quality gate); 0: anywhere
    int                       boundSlack = 0;  ///< board units
    float                     astar = 1.2f;    ///< the distance left counts this much more than it costs at least (VPR's astar_fac)
    float                     pfStart = 1.0f;  ///< the price of sharing a cell in the first round (VPR's initial_pres_fac)
    float                     pfGrowth = 1.6f; ///< and how much it grows each round (VPR's pres_fac_mult)
    bool                      record = false;  ///< keep each variant's timeline (GRID_RESULT::timeline)
    bool                      fillsOut = false; ///< zone fills (but teardrops') are no obstacle: the caller takes them out (a dry run that would)
    bool                      space = false;   ///< keep the winner's free space per net class (GRID_RESULT::space) for rooms
    /// @brief A paused job: true while the variants wait between two nets; aSerial / aBy / aN the last
    /// job_step (KopenapiJobHeld).  Any thread
    std::function<bool( uint64_t& aSerial, std::string& aBy, int& aN )> held;
    /// @brief With record: the timeline before the variants start (calling thread); it grows while they run
    std::function<void( const std::shared_ptr<GRID_TIMELINE>& )> timelineStarted;
    /// @brief A branch: the lane branchLane of this timeline goes on after its step branchStep as a new
    /// lane of the same timeline (the board must be the one the run started from)
    std::shared_ptr<GRID_TIMELINE> branchOf;
    int                       branchLane = -1;
    size_t                    branchStep = 0;
    /// @brief A branch over an edited board: the step's state taken as it is (copper, history,
    /// rounds), the nets the edit broke routed first in a new round; cold when the grid or nets differ
    bool                      warm = false;
    /// @brief The step's history: kept, cleared, or cleared where the world changed (and a tile
    /// around)
    enum WARM_HISTORY { KEEP, CLEAR, CLEAR_EDITED };
    WARM_HISTORY              warmHistory = KEEP;
    int                       schedule = 0;    ///< GRID_STRATEGY::schedule of the built-in variants
    float                     histDecay = 1.0f; ///< GRID_STRATEGY::histDecay of the built-in variants
    int                       recent = 2;      ///< GRID_STRATEGY::recent of the built-in variants
    std::vector<GRID_STRATEGY> strategies;     ///< the variants to race; empty: the built-ins
    std::atomic<bool>*        cancel = nullptr;

    /// @brief Called on the calling thread while the variants run, about every 50 ms; false stops them
    std::function<bool( const std::vector<GRID_VARIANT_PROGRESS>& )> progress;

    /// @brief Given the variants' progress as it is now while they run (null once they are done):
    /// for a status read while the job is paused, when progress is not called
    std::function<void( std::function<std::vector<GRID_VARIANT_PROGRESS>()> )> live;
};

/// @brief A run of track on one layer: its corners from end to end
struct GRID_TRACK
{
    PCB_LAYER_ID          layer = UNDEFINED_LAYER;
    std::vector<VECTOR2I> points;
};

/// @brief An end let out by the second lattice: copper from inside its pad to a cell of the grid
struct GRID_EXIT
{
    int        end = 0;
    uint32_t   state = 0;   ///< the grid state the copper ends on
    GRID_TRACK track;
};

/// @brief An end that fixed copper walls in: the room it has and what closes it
struct GRID_WALL
{
    int    end = 0;     ///< index into the net's ends
    size_t room = 0;    ///< free states reachable from the end
    int    layers = 0;  ///< routing layers the end is on

    /// @brief Who closes the room: a net that alone may pass there (-1 none: keep-out, edge, a hole,
    /// a pad of no net), the blocked cell nearest the end and on which routing layer (-1 the via plane)
    struct BY
    {
        int      owner = 0;
        VECTOR2I at;
        int      layer = 0;
        int      cells = 0;
    };

    std::vector<BY> by;

    /// @brief The closed cells round the room (up to 1024): centre and routing layer, -1 the via plane
    std::vector<std::pair<VECTOR2I, int>> closed;
};

struct GRID_NET_RESULT
{
    std::vector<GRID_TRACK> tracks;
    std::vector<VECTOR2I>   vias;
    std::vector<bool>       reached;   ///< per end: joined to the first end
    bool                    complete = false;
    double                  length = 0;   ///< board units
    std::vector<GRID_WALL>  walls;     ///< ends that fixed copper walls in before any search
    std::vector<int>        halfCellExits;   ///< ends let out on the lattice half a cell off (their exit is in tracks)
};

/// @brief A net still crowded when negotiation ended: the first place and the nets there
struct CROWDING
{
    int              net = 0;
    VECTOR2I         at;
    int              layer = -1;   ///< index into the routing layers, -1 a via
    std::vector<int> by;
};

struct GRID_SPACE;

struct GRID_RESULT
{
    std::vector<GRID_NET_RESULT> nets;   ///< in the order of the request
    std::string                  variant;
    int                          rounds = 0;
    int                          conflictsLeft = 0;   ///< nets dropped to make the rest legal
    int                          crowdedLeftOut = 0;  ///< stopped in its rounds: crowded nets not given
    int                          cell = 0;
    int64_t                      expanded = 0;
    double                       buildMs = 0;
    double                       routeMs = 0;
    int                          halfCellTried = 0;   ///< walled fine-pitch ends tried on the half-cell lattice
    int                          halfCellWon = 0;     ///< ... let out there
    double                       halfCellMs = 0;      ///< their search (part of buildMs)
    double                       corridorMs = 0;      ///< the coarse routes of corridorCost (part of buildMs)
    double                       corridorOver = 0;    ///< what of them stayed over the room (GRID_CAPACITY)
    std::vector<std::string>     variantsTried;
    int64_t                      laneBytes = 0;       ///< one lane's search state (estimate)
    int                          lanesMemoryAllows = 0; ///< within GRID_PARAMS::memoryBudget
    std::vector<std::string>     variantsAbandoned;   ///< stopped in their rounds once another joined everything
    std::string                  error;               ///< nothing routed: why (a branch over another board)
    int                          branchLane = -1;     ///< the lane a branch was recorded as
    double                       restoreMs = 0;       ///< a branch: replaying its parent up to the step
    double                       printMs = 0;         ///< hashing the board as the search sees it (recorded / a branch)
    std::string                  cold;                ///< a warm branch routed cold instead: why
    int                          warmRound = 0;       ///< a warm branch: the round it went on in
    int                          warmEditedTiles = 0; ///< a warm branch: tiles of the world that changed
    /// @brief A warm branch: the nets whose copper at the step the edit broke (net code, why), routed
    /// first
    std::vector<std::pair<int, std::string>> warmAffected;

    /// @brief Per variant tried: when it finished, its search states per stage, ends joined, vias
    struct VARIANT_STATS
    {
        std::string          name;
        double               ms = 0;
        std::vector<int64_t> expandedByStage;
        long                 reached = 0;
        long                 vias = 0;
        bool                 abandoned = false;
    };

    std::vector<VARIANT_STATS> variantStats;

    /// @brief The winner's search effort per stage (rounds, legalising, the short again, fewer vias,
    /// pulling tight) and the rounds' share
    struct SEARCH_STATS
    {
        struct COUNTS
        {
            int64_t searches = 0;        ///< tree to an end left
            int64_t windows = 0;         ///< windows searched (a search widens its window when it fails)
            int64_t wholeBoard = 0;      ///< windows that took the whole board
            int64_t overBudget = 0;      ///< windows that ran out of states
            int64_t failed = 0;          ///< searches that reached no end
            int64_t seeds = 0;           ///< tree states a window starts from
            int64_t expanded = 0;        ///< states of all windows
            int64_t expandedLost = 0;    ///< states of windows whose path was not taken
            int64_t floods = 0;          ///< reachability floods over the board
            int64_t floodsShut = 0;      ///< floods that found no end
            int64_t floodVisited = 0;    ///< states those floods visited
            int64_t widenedEmpty = 0;    ///< states of windows that found nothing and were widened
            int64_t widenedThrough = 0;  ///< states of windows whose via path was tried again wider
            int64_t detours = 0;         ///< wider windows tried after a via path
            int64_t detoursWon = 0;      ///< of them, the ones that found a cheaper path
            int64_t redone = 0;          ///< nets routed again (fewer vias)
            int64_t kept = 0;            ///< of them, kept
            int64_t noneSaved = 0;       ///< dropped: no via fewer
            int64_t joinedLess = 0;      ///< dropped: fewer ends joined
            int64_t tooLong = 0;         ///< dropped: longer than the vias saved allow
            int64_t keptStates = 0;      ///< states of the kept ones
            int64_t droppedStates = 0;   ///< states of the dropped ones
        };

        std::vector<COUNTS>  byStage = std::vector<COUNTS>( 5 );
        std::vector<int>     todoByRound;       ///< nets routed in each round
        std::vector<int64_t> expandedByRound;   ///< states searched in each round
        std::vector<double>  msByRound;         ///< each round's time
    };

    SEARCH_STATS searchStats;
    std::vector<int>             crowdedByRound;   ///< the winner's nets still crowded after each round
    std::string                  roundsStop;       ///< why its rounds ended: converged, trend, stalled, max_rounds
    std::vector<CROWDING>        crowdedAtEnd;     ///< still crowded when its rounds ended
    std::vector<int64_t>         expandedByStage;   ///< the winner's: rounds, legalising, the short again, fewer vias
    std::vector<std::pair<int, int64_t>> costliest;   ///< the winner's nets that took the most search states
    std::shared_ptr<GRID_TIMELINE>    timeline;    ///< with GRID_PARAMS::record: every variant's steps
    std::shared_ptr<const GRID_SPACE> space;   ///< with GRID_PARAMS::space
};

/// @brief The grid as the winner left it: per net class and routing layer, which cells a track's
/// centre may take (fixed copper and every net's planned copper with its clearance)
struct GRID_SPACE
{
    VECTOR2I origin;
    int      cell = 1;
    int      nx = 0, ny = 0;
    std::vector<PCB_LAYER_ID>         layers;   ///< the routing layers
    std::vector<int>                  sizesOf;  ///< per net of the request: its class
    std::vector<int>                  codeOf;   ///< per net of the request: its net code
    std::vector<std::vector<int32_t>> taken;    ///< per class: layers * cells; 0 free, a net code: only that net, -1 none

    /// @brief A track of the request's net aNet may run through the cell
    bool Free( int aNet, int aLayer, int aX, int aY ) const;
};

/// @brief Rooms of corridors from a grid's free space.  The free space is shared out between the nets'
/// ways: each free cell goes to the way nearest it (a breadth-first growth from every way at once,
/// through the cells free for that way's net), so a net's space reaches the next obstacle or half way
/// to the next net's way.  A straight run's cells are widened while the cells stay the net's; one
/// net's rooms may share cells, other nets' rooms never do
class GRID_ROOMS
{
public:
    /// @brief aWays: the grid's copper per net of the request (GRID_RESULT::nets)
    GRID_ROOMS( std::shared_ptr<const GRID_SPACE> aSpace, const std::vector<GRID_NET_RESULT>& aWays );

    /// @brief The rooms of the run aFrom -> aTo of the request's net aNet on aLayer (board units, in
    /// order along the run): one when the run is axis-parallel, a room per cell of a diagonal; none
    /// without a space or off the routing layers
    std::vector<BOX2I> Rooms( int aNet, PCB_LAYER_ID aLayer, const VECTOR2I& aFrom, const VECTOR2I& aTo );

    /// @brief The box of the net aNet's space round aAt on aLayer: its cell widened on every side while
    /// the cells stay the net's (no room claimed); none when the cell is not the net's
    std::optional<BOX2I> SpaceAt( int aNet, PCB_LAYER_ID aLayer, const VECTOR2I& aAt ) const;

private:
    std::shared_ptr<const GRID_SPACE> m_space;
    std::vector<int32_t>              m_owner;     ///< layers * cells: the net (request index + 1) whose space it is
    std::vector<int32_t>              m_claimed;   ///< layers * cells: the net (request index + 1) whose room has it
};

/// @brief The way one connection takes through its net's copper on the grid: runs of track per
/// layer from end to end, a via where the layer changes
struct GRID_CORRIDOR
{
    struct RUN
    {
        PCB_LAYER_ID          layer = UNDEFINED_LAYER;
        std::vector<VECTOR2I> points;
    };

    bool                  found = false;
    std::vector<RUN>      runs;
    std::vector<VECTOR2I> vias;
    double                length = 0;   ///< board units
};

/// @brief The path between two ends of a net in its grid copper (the net's tracks and vias as a
/// graph, a run's end on another run of its layer joined there, each of aNet's ends joining the copper
/// within aTolerance of it on its layers)
GRID_CORRIDOR GridCorridor( const GRID_NET& aNet, const GRID_NET_RESULT& aCopper, const BOARD_CONNECTED_ITEM* aFrom,
                            const BOARD_CONNECTED_ITEM* aTo, int aTolerance );

/// @brief A piece of a net's grid copper between two junctions: ends of the net (a, b: indices into
/// GRID_NET::ends) or a point where three ways meet (-1; b's at bAt on bLayer); a is an end when either is
struct GRID_BRANCH
{
    int           a = -1, b = -1;
    VECTOR2I      bAt;
    PCB_LAYER_ID  bLayer = UNDEFINED_LAYER;
    GRID_CORRIDOR way;
};

/// @brief The net's grid copper cut at its junctions (the net's ends, points where three ways meet);
/// pieces that end nowhere are left out
std::vector<GRID_BRANCH> GridBranches( const GRID_NET& aNet, const GRID_NET_RESULT& aCopper, int aTolerance );

/**
 * Join each net's ends over one grid of the board, all nets together: negotiated congestion
 * (PathFinder: every net routes through the cheapest cells, sharing costs more each round and a
 * place fought over keeps a history cost) until no two nets crowd each other.  The obstacles are
 * read from the board once on the calling thread (the board's rule for each pair, holes, keep-outs,
 * the edge); the search runs in variants on worker threads (net order, layer directions) that never
 * touch the board, and the best legal result is returned (fewest nets left out, then vias, then
 * length; ties to the first variant).  Vias cost more near fine-pitch packages; around chips (pads on
 * four sides, or an array outside its balls) only the chip's own nets put vias while the board
 * routes: the other nets only when left short, and once every net is joined in the pass that saves
 * vias.  Signal vias cost more the nearer they are to a chip's pads (viaAway).  Bundles (GRID_NET::group)
 * are routed first in each variant, member by member, and a cell beside a member's copper costs less
 * to the other members (hug): the bundle runs side by side.
 */
GRID_RESULT RouteOnGrid( BOARD* aBoard, const std::vector<GRID_NET>& aNets, const GRID_PARAMS& aParams );

/// @brief The variants raced when GRID_PARAMS::strategies is empty, in the order lanes are dropped from
/// the end: mixed net orders, layer directions and first-round prices (relative to aParams.pfStart)
std::vector<GRID_STRATEGY> GridBuiltinStrategies( const GRID_PARAMS& aParams );

/// @brief How much of the board's free space the connections need, on a coarse grid of tiles over
/// the pass's own map (the same obstacles, per routing layer): per tile side and layer, how many
/// tracks of the reference class cross it; per tile, how many vias fit. Every connection (each net's
/// ends joined by a spanning tree) is routed over the tiles with negotiated congestion; the tile
/// sides and tiles still over their room after the best round are the places that do not fit. Two nets on one
/// layer that share a stretch of tiles and leave it on the other sides than they came in must cross there:
/// one of them needs a via (kind crossing). Steps out of a connection's own end tiles are its fan-out and not counted against a side
struct GRID_CAPACITY
{
    std::string               error;
    VECTOR2I                  origin;
    int                       tileSize = 0;   ///< board units
    int                       cell = 0;       ///< the map's cell (board units); a tile is tileSize / cell cells
    float                     viaArea = 0;    ///< cells one via takes with its room: a tile's via room is its free via cells over this
    int                       tnx = 0, tny = 0;
    std::vector<PCB_LAYER_ID> layers;
    int                       refClass = 0;   ///< the class most nets have: room counted in its tracks
    int                       refPitch = 0;   ///< its track width plus clearance
    std::vector<float>        capE, capS;     ///< per layer * tiles: tracks across the east / south side
    std::vector<std::vector<std::array<int32_t, 2>>> probeCells; ///< per class: the probed side's cell pairs (inside, outside): 0 free, net code, -1 closed
    std::vector<float>        probeRoom, probeOwn; ///< per class: the probed side's room and own room
    std::vector<int32_t>      probeOwner;      ///< per class: the probed side's owner (0 none, -1 several)
    std::vector<std::vector<int32_t>> probeVia; ///< per class: the probed tile's via cells row by row: 0 free, net code, -1 closed
    std::vector<float>        probeViaRoom;    ///< per class: the probed tile's via room
    std::vector<float>        useE, useS;     ///< and the best round's use (in reference tracks; a via in a tile beside takes half a via pitch)
    std::vector<float>        viaCap, viaUse; ///< per tile
    std::vector<float>        crossH, crossV; ///< per layer * tiles: tracks through west-east / north-south
    std::vector<float>        crossings;      ///< per layer * tiles: pairs of nets that must cross there
    std::vector<uint8_t>      crossVerdict;   ///< per layer * tiles with a crossing left: 1 every way round it makes new conflicts, 2 no via room for a way round, 3 the other layers are walled there
    int                       repairKept = 0; ///< moves the repair kept
    int                       viasDropped = 0; ///< stretches between two vias the repair put on a neighbour layer
    double                    repairMs = 0;
    std::vector<std::vector<int>> netsE, netsS, netsVia, netsCross; ///< per side / tile over its room: net codes

    struct LINK
    {
        int                   net = 0;        ///< net index of the pass's map
        int                   code = 0;       ///< its net code
        int                   a = 0, b = 0;   ///< its ends (GRID_NET::ends)
        std::vector<uint32_t> nodes;          ///< layer * tiles + tile, from a to b; empty: walled off
        bool                  over = false;   ///< passes a side or tile over its room
    };

    std::vector<LINK>   links;
    std::vector<double> overByRound;          ///< tracks (and vias) over the room, per round
    std::vector<std::array<double, 3>> overKindsByRound; ///< of that: sides (passes), vias, crossings
    int                 bestRound = -1;
    double              buildMs = 0, routeMs = 0;
};

GRID_CAPACITY GridCapacity( BOARD* aBoard, const std::vector<GRID_NET>& aNets, const GRID_PARAMS& aParams, int aTileSize,
                            int aRounds, int aViaCost );
