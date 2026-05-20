// Final.cpp
// Julian Barba, CISP 400
// 12/10/24

#include <iostream>
#include <iomanip>
#include <cstdlib>
#include <ctime>
#include <string>

using namespace std;

// ============================================================
//  Simulation constants
//  Stored as named constants so any parameter can be adjusted
//  from one place without hunting through the code.
//  Modify these to explore how mutation rate, population size,
//  battery density, and generation count affect evolution speed.
// ============================================================

const int POP_SIZE     = 200;   // total robots alive in any one generation
const int NUM_GENES    = 16;    // number of genes in every robot's genome
const int GEN_COUNT    = 1000;  // how many generations the simulation runs
const int GRID_SIZE    = 10;    // the map is GRID_SIZE x GRID_SIZE tiles
const int START_ENERGY = 5;     // energy every robot begins its life with
const int BATT_ENERGY  = 5;     // energy reward for picking up one battery
const int MOVE_COST    = 1;     // energy spent per attempted move (even wall hits)
const int BATT_PCT     = 40;    // percent chance any interior tile spawns a battery
const int MUT_RATE     = 5;     // percent chance a single gene swap produces a mutation
const int GRAPH_WIDTH       = 60;   // character width of the console fitness bar graph
const int GRAPH_ROWS        = 20;   // how many generation samples appear in the graph
const int DON_JUAN_PARTNERS = 4;    // how many extra partners the Don Juan robot breeds with

// ============================================================
//  Sensor state codes
//  Each sensor reads the tile directly adjacent to the robot
//  in one cardinal direction and reports one of these values.
//  SEN_DONTCARE (3) is a wildcard that matches any sensor value
//  during gene pattern matching - it gives genes flexibility.
// ============================================================

const int SEN_EMPTY    = 0;
const int SEN_WALL     = 1;
const int SEN_BATTERY  = 2;
const int SEN_DONTCARE = 3;
const int NUM_SEN_VALS = 4;    // total number of distinct sensor values

// ============================================================
//  Action codes
//  The fifth codon of each gene tells the robot which direction
//  to attempt to move when that gene's pattern is matched.
// ============================================================

const int ACT_NORTH   = 0;
const int ACT_SOUTH   = 1;
const int ACT_EAST    = 2;
const int ACT_WEST    = 3;
const int ACT_RANDOM  = 4;
const int NUM_ACTIONS = 5;    // total number of distinct robot actions

// ============================================================
//  Map tile codes
//  These intentionally mirror sensor codes 0-2 so a tile value
//  can be passed directly to MatchGene without any translation.
// ============================================================

const int TILE_EMPTY   = 0;
const int TILE_WALL    = 1;
const int TILE_BATTERY = 2;

// ============================================================
//  Function Prototypes
// ============================================================

// Prototype - seed rand() once at startup with the current time
void SeedRandom();

// Prototype - return a uniformly distributed random int in [lo, hi] inclusive
int RandRange(int lo, int hi);

// Prototype - fill a GRID_SIZE x GRID_SIZE map with border walls and random batteries
void GenerateMap(int map[GRID_SIZE][GRID_SIZE]);

// Prototype - place the robot on a random open interior tile (never on a wall)
void PlaceRobot(const int map[GRID_SIZE][GRID_SIZE], int &rx, int &ry);

// Prototype - read the four cardinal sensors around the robot's current position
void ReadSensors(const int map[GRID_SIZE][GRID_SIZE],
                 int rx, int ry,
                 int &north, int &south, int &east, int &west);

// Prototype - scan the genome for the first matching gene and return its action code
int MatchGene(const int genome[NUM_GENES][5], int n, int s, int e, int w);

// Prototype - run a single robot on a fresh map until it dies; return energy harvested, output turns survived
int RunRobot(const int genome[NUM_GENES][5], int &turnsOut);

// Prototype - fill all 16 genes with random sensor and action codes (first generation only)
void RandomGenome(int genome[NUM_GENES][5]);

// Prototype - combine two parent genomes into one child genome and apply mutation
void BreedGenome(const int parentA[NUM_GENES][5],
                 const int parentB[NUM_GENES][5],
                 int       child[NUM_GENES][5]);

// Prototype - sort genomes, fitness, and turns arrays together in descending order by fitness
void SortPopulation(int genomes[POP_SIZE][NUM_GENES][5], int fitness[POP_SIZE], int turns[POP_SIZE]);

// Prototype - draw a scaled horizontal bar chart of average fitness over time
void PrintFitnessGraph(const float avgFitness[], int totalGens);

// Prototype - print the best robot's genome as a formatted human-readable table
void PrintBestGenome(const int genome[NUM_GENES][5]);

// Prototype - breed the top robot with DON_JUAN_PARTNERS random survivors, filling dead slots
void DonJuanBreed(int genomes[POP_SIZE][NUM_GENES][5], int halfPop, int &deadSlot);

// Prototype - display the program greeting when the program first launches
void ProgramGreeting();

// ============================================================
//  main
//  Owns the population arrays and drives the generation loop.
//  Delegates all simulation and breeding logic to helper functions.
// ============================================================
int main() {

    // Specification C1 - Program Greeting
    ProgramGreeting();

    // Specification C2 - Seed RNG before any random calls are made
    SeedRandom();

    // Specification C3 - Declare population storage
    // Parallel arrays track genomes, fitness scores, turns survived,
    // and per-generation averages for both fitness and turns.
    // Plain arrays are used to stay at the abstraction level of CISP 400.
    int   genomes[POP_SIZE][NUM_GENES][5];
    int   fitness[POP_SIZE];
    int   turns[POP_SIZE];
    float avgFitness[GEN_COUNT];
    float avgTurns[GEN_COUNT];

    // Specification B1 - First generation uses randomly generated genomes
    // Every generation after this one inherits its genes through breeding.
    for (int i = 0; i < POP_SIZE; i++) {
        RandomGenome(genomes[i]);
        fitness[i] = 0;
        turns[i]   = 0;
    }

    // --------------------------------------------------------
    //  Main generation loop
    //  Each iteration completes one full evolutionary cycle:
    //    1. Run every robot on its own random map and score it
    //    2. Record generation averages for fitness and turns
    //    3. Sort survivors to the top half of the arrays
    //    4. Breed survivors into the vacated bottom half slots
    //    5. Don Juan takes extra partners from remaining slots
    // --------------------------------------------------------
    for (int gen = 0; gen < GEN_COUNT; gen++) {

        // Specification B2 - Run every robot through its own fresh random map
        // Giving each robot a unique map is important: if they shared one,
        // early robots would deplete batteries that later robots also need.
        for (int i = 0; i < POP_SIZE; i++) {
            fitness[i] = RunRobot(genomes[i], turns[i]);
        }

        // Accumulate totals then divide to compute generation averages
        float totalFit   = 0.0f;
        float totalTurns = 0.0f;

        for (int i = 0; i < POP_SIZE; i++) {
            totalFit   += static_cast<float>(fitness[i]);
            totalTurns += static_cast<float>(turns[i]);
        }

        avgFitness[gen] = totalFit   / static_cast<float>(POP_SIZE);
        avgTurns[gen]   = totalTurns / static_cast<float>(POP_SIZE);

        // Specification B3 - Sort population descending by fitness
        // After the sort, indices 0 through halfPop-1 hold survivors;
        // indices halfPop through POP_SIZE-1 hold the bots to replace.
        SortPopulation(genomes, fitness, turns);

        // Specification A1 - Replace the bottom 50% with offspring of the top 50%
        // Survivors are paired sequentially (0&1, 2&3, ...) and each pair
        // produces exactly two children, keeping the population fixed at POP_SIZE.
        int halfPop = POP_SIZE / 2;

        for (int i = 0; i < halfPop; i += 2) {

            // First child: parentA supplies genes 0-7, parentB supplies genes 8-15
            BreedGenome(genomes[i], genomes[i + 1], genomes[halfPop + i]);

            // Second child: parents swapped so siblings are not genetically identical
            BreedGenome(genomes[i + 1], genomes[i], genomes[halfPop + i + 1]);
        }

        // Specification A5 - Don Juan robot breeds with multiple random partners
        // Every survivor pair has already reproduced above. The Don Juan then
        // overwrites the last DON_JUAN_PARTNERS child slots with bonus offspring,
        // giving the top robot extra representation in the next generation.
        int deadSlot = POP_SIZE - 1;
        DonJuanBreed(genomes, halfPop, deadSlot);
    }

    // Specification C4 - Print the full per-generation average fitness and turns table
    cout << "\n===== Average Fitness and Turns Per Generation =====\n";
    cout << left << setw(12) << "Generation"
         << setw(26) << "Avg Energy Harvested"
         << "Avg Turns Survived\n";
    cout << string(56, '-') << "\n";

    for (int i = 0; i < GEN_COUNT; i++) {
        cout << left  << setw(12) << (i + 1)
             << fixed << setprecision(2)
             << setw(26) << avgFitness[i]
             << avgTurns[i] << "\n";
    }

    // Specification A2 - Console bar graph of fitness improvement over time
    PrintFitnessGraph(avgFitness, GEN_COUNT);

    // Display the evolved genome of the best robot from the final generation
    cout << "\n===== Best Robot - Final Generation Genome =====\n";
    PrintBestGenome(genomes[0]);

    // Summary comparing the best individual score against the generation average
    cout << "\nFinal generation best energy harvested : " << fitness[0] << " energy\n";
    cout << "Final generation best turns survived   : " << turns[0]   << " turns\n";
    cout << "Final generation avg  energy harvested : "
         << fixed << setprecision(2) << avgFitness[GEN_COUNT - 1] << " energy\n";
    cout << "Final generation avg  turns survived   : "
         << fixed << setprecision(2) << avgTurns[GEN_COUNT - 1]   << " turns\n";

    // Closing observations on what the simulation reveals
    cout << "\n===== Observations =====\n";
    cout << "Fitness improves steadily as robots evolve better battery-seeking\n";
    cout << "strategies. Wall avoidance emerges naturally because bots that keep\n";
    cout << "bumping walls waste energy and die before they can reproduce.\n";
    cout << "The best robot typically far outperforms the average, especially\n";
    cout << "in later generations once selection pressure has had time to build.\n";
    cout << "Improvement plateaus once the easy fitness gains are exhausted,\n";
    cout << "which mirrors what we observe in biological evolution as well.\n";

    return 0;

}

// ============================================================
//  Function Definitions  (all defined below main per style guide)
// ============================================================

// Seed rand() once at startup with the current time
void SeedRandom() {
    // Seeding with the current time ensures a different random sequence each run.
    // Without a seed, rand() always produces the exact same sequence, which
    // would mean every simulation run yields identical results - useless for study.
    srand(static_cast<unsigned int>(time(0)));

}

// Return a uniformly distributed random integer between lo and hi, inclusive
int RandRange(int lo, int hi) {
    // Modulo maps rand()'s output into the requested range.
    return lo + rand() % (hi - lo + 1);

}

// Fill a GRID_SIZE x GRID_SIZE map with border walls and random batteries
void GenerateMap(int map[GRID_SIZE][GRID_SIZE]) {
    // Constructs a fresh 10x10 grid for one robot's simulation run.
    // The outermost ring of tiles always becomes TILE_WALL to form the boundary.
    // Interior tiles are randomly set to TILE_BATTERY at BATT_PCT% probability;
    // all other interior tiles default to TILE_EMPTY.
    // A brand-new map is generated per robot so no two robots share a layout.
    for (int row = 0; row < GRID_SIZE; row++) {
        for (int col = 0; col < GRID_SIZE; col++) {

            // Check whether this tile sits on the outermost border ring
            bool onBorder = (row == 0 || row == GRID_SIZE - 1 ||
                             col == 0 || col == GRID_SIZE - 1);
            if (onBorder) {
                map[row][col] = TILE_WALL;
                continue;
            }

            // Interior tile: random roll determines battery or empty
            if (RandRange(1, 100) <= BATT_PCT) {
                map[row][col] = TILE_BATTERY;
            } else {
                map[row][col] = TILE_EMPTY;
            }
        }
    }

}

// Place the robot on a random open interior tile (never on a wall)
void PlaceRobot(const int map[GRID_SIZE][GRID_SIZE], int &rx, int &ry) {
    // Repeatedly samples random interior coordinates until a non-wall tile is found.
    // With BATT_PCT at 40% and no interior walls the loop almost always exits
    // on the very first attempt, so the performance impact is negligible.
    do {
        rx = RandRange(1, GRID_SIZE - 2);
        ry = RandRange(1, GRID_SIZE - 2);
    } while (map[ry][rx] == TILE_WALL);

}

// Read the four cardinal sensors around the robot at position (rx, ry)
void ReadSensors(const int map[GRID_SIZE][GRID_SIZE],
                 int rx, int ry,
                 int &north, int &south, int &east, int &west) {
    // Tile codes 0-2 mirror sensor codes 0-2 exactly, so the raw map
    // values can be forwarded to MatchGene with no conversion needed.
    // North is one row up (lower row index), south is one row down.
    // East is one column right, west is one column left.
    north = map[ry - 1][rx];
    south = map[ry + 1][rx];
    east  = map[ry][rx + 1];
    west  = map[ry][rx - 1];

}

// Scan the genome for the first matching gene and return its action code
int MatchGene(const int genome[NUM_GENES][5], int n, int s, int e, int w) {
    // Scans genes 0 through 15 and returns the action of the first gene
    // whose four sensor positions all agree with the current sensor reading.
    // SEN_DONTCARE in any position acts as a wildcard and always matches.
    // If no gene matches, gene 16 (index 15) fires as the mandatory default.
    for (int g = 0; g < NUM_GENES; g++) {

        bool match = true;

        // A mismatch on any non-wildcard position disqualifies the gene immediately
        if (genome[g][0] != SEN_DONTCARE && genome[g][0] != n) match = false;
        if (genome[g][1] != SEN_DONTCARE && genome[g][1] != s) match = false;
        if (genome[g][2] != SEN_DONTCARE && genome[g][2] != e) match = false;
        if (genome[g][3] != SEN_DONTCARE && genome[g][3] != w) match = false;

        if (match) {
            // Codon position [4] holds the action code for this gene
            return genome[g][4];
        }
    }

    // No gene matched - fall through to the last gene's action as the default
    return genome[NUM_GENES - 1][4];

}

// Run a single robot on a fresh map until it dies; return energy harvested, output turns survived
int RunRobot(const int genome[NUM_GENES][5], int &turnsOut) {
    // Simulates one complete robot lifetime on a freshly generated random map.
    // The robot acts every turn until its energy reaches zero.
    // Returns total energy harvested from batteries as the fitness score.
    // Writes the number of turns survived into turnsOut for secondary tracking.

    int map[GRID_SIZE][GRID_SIZE];
    GenerateMap(map);

    // Find a valid non-wall starting position for this robot
    int rx = 0;
    int ry = 0;
    PlaceRobot(map, rx, ry);

    int energy          = START_ENERGY;
    int energyHarvested = 0;
    int turnsSurvived   = 0;

    // Each iteration of this loop is one complete turn of the robot's life
    while (energy > 0) {

        // Count this turn before acting - the robot is alive at the start of it
        turnsSurvived++;

        // Sample the four tiles adjacent to the robot's current position
        int northSen = 0;
        int southSen = 0;
        int eastSen  = 0;
        int westSen  = 0;
        ReadSensors(map, rx, ry, northSen, southSen, eastSen, westSen);

        // Ask the genome for the action to take given the current sensor state
        int action = MatchGene(genome, northSen, southSen, eastSen, westSen);

        // A random action resolves to one of the four cardinal directions
        if (action == ACT_RANDOM) {
            action = RandRange(ACT_NORTH, ACT_WEST);
        }

        // Compute the destination tile for the chosen direction
        int nx = rx;
        int ny = ry;

        if      (action == ACT_NORTH) ny--;
        else if (action == ACT_SOUTH) ny++;
        else if (action == ACT_EAST)  nx++;
        else if (action == ACT_WEST)  nx--;

        // Wall collisions block movement but still cost a full turn of energy
        if (map[ny][nx] != TILE_WALL) {
            rx = nx;
            ry = ny;
        }

        // Deduct movement cost regardless of whether the move was successful
        energy -= MOVE_COST;

        // Pick up any battery at the robot's current position and remove it from the map
        if (map[ry][rx] == TILE_BATTERY) {
            energy          += BATT_ENERGY;
            energyHarvested += BATT_ENERGY;
            map[ry][rx]      = TILE_EMPTY;
        }
    }

    // Write turns survived out to the caller for secondary tracking
    turnsOut = turnsSurvived;

    // Return total energy harvested as the primary fitness score
    return energyHarvested;

}

// Fill all 16 genes with random sensor and action codes (first generation only)
void RandomGenome(int genome[NUM_GENES][5]) {
    // Generates a fully random genome for a first-generation robot.
    // Each of the 16 genes receives four random sensor pattern codons (0-3)
    // and one random action codon (0-4).
    // This function is called ONLY during initial population setup.
    // All subsequent robots receive their genes through BreedGenome().
    for (int g = 0; g < NUM_GENES; g++) {
        // Codons 0-3 are sensor pattern values (0=Empty, 1=Wall, 2=Battery, 3=DontCare)
        genome[g][0] = RandRange(0, NUM_SEN_VALS - 1);
        genome[g][1] = RandRange(0, NUM_SEN_VALS - 1);
        genome[g][2] = RandRange(0, NUM_SEN_VALS - 1);
        genome[g][3] = RandRange(0, NUM_SEN_VALS - 1);
        // Codon 4 is the action value (0=North, 1=South, 2=East, 3=West, 4=Random)
        genome[g][4] = RandRange(0, NUM_ACTIONS  - 1);
    }

}

// Combine two parent genomes into one child genome and apply mutation
void BreedGenome(const int parentA[NUM_GENES][5],
                 const int parentB[NUM_GENES][5],
                 int       child[NUM_GENES][5]) {
    // Produces one child genome using an 8/8 midpoint crossover:
    //   genes 0  through 7  are inherited from parentA
    //   genes 8  through 15 are inherited from parentB
    // After each gene is copied, a MUT_RATE% random check determines whether
    // one randomly selected codon within that gene gets replaced with a new
    // random value. Mutation preserves genetic diversity across generations
    // and prevents the population from converging prematurely on a local optimum.
    for (int g = 0; g < NUM_GENES; g++) {

        // First half of genes from parentA, second half from parentB
        const int (*src)[5] = (g < NUM_GENES / 2) ? parentA : parentB;

        // Copy all five codons from the selected parent into the child
        for (int c = 0; c < 5; c++) {
            child[g][c] = src[g][c];
        }

        // Specification A3 - Mutation: 5% chance per gene during crossover
        // Without occasional mutations the population would eventually collapse
        // to near-identical genomes and lose the ability to keep improving.
        if (RandRange(1, 100) <= MUT_RATE) {

            int mutCodon = RandRange(0, 4);  // randomly select which codon to alter

            if (mutCodon < 4) {
                // Overwrite a sensor pattern codon with a new random sensor value
                child[g][mutCodon] = RandRange(0, NUM_SEN_VALS - 1);
            } else {
                // Overwrite the action codon with a new random action value
                child[g][4] = RandRange(0, NUM_ACTIONS - 1);
            }
        }
    }

}

// Sort genomes, fitness, and turns arrays together in descending fitness order
void SortPopulation(int genomes[POP_SIZE][NUM_GENES][5], int fitness[POP_SIZE], int turns[POP_SIZE]) {
    // Bubble sort keeps all three parallel arrays in sync.
    // When two fitness scores are swapped, their corresponding genomes
    // and turns values must also be swapped so all arrays stay aligned.
    for (int i = 0; i < POP_SIZE - 1; i++) {
        for (int j = 0; j < POP_SIZE - 1 - i; j++) {

            if (fitness[j] < fitness[j + 1]) {

                // Swap the two fitness scores
                int tmpFit     = fitness[j];
                fitness[j]     = fitness[j + 1];
                fitness[j + 1] = tmpFit;

                // Swap the matching turns values to keep arrays aligned
                int tmpTurns   = turns[j];
                turns[j]       = turns[j + 1];
                turns[j + 1]   = tmpTurns;

                // Swap the matching genomes to keep arrays aligned
                int tmpGene[NUM_GENES][5];
                for (int g = 0; g < NUM_GENES; g++) {
                    for (int c = 0; c < 5; c++) {
                        tmpGene[g][c]        = genomes[j][g][c];
                        genomes[j][g][c]     = genomes[j + 1][g][c];
                        genomes[j + 1][g][c] = tmpGene[g][c];
                    }
                }
            }
        }
    }

}

// Draw a scaled horizontal bar chart of average fitness over time
void PrintFitnessGraph(const float avgFitness[], int totalGens) {
    // Samples GRAPH_ROWS evenly-spaced points across all generations and draws
    // a horizontal bar chart in the console. Each bar is scaled relative to
    // the peak average fitness so the strongest generation fills exactly
    // GRAPH_WIDTH characters. This gives an instant visual confirmation that
    // evolution is producing measurable improvement across the simulation.

    cout << "\n===== Fitness Over Time (bar graph) =====\n";

    // Find the highest average fitness value across all generations for scaling
    float maxFit = 0.0f;

    for (int i = 0; i < totalGens; i++) {
        if (avgFitness[i] > maxFit) {
            maxFit = avgFitness[i];
        }
    }

    // Guard against the degenerate case where every generation scored zero
    if (maxFit <= 0.0f) {
        cout << "(No fitness data to display)\n";
        return;
    }

    // Determine how many generations to skip between displayed rows
    int step = totalGens / GRAPH_ROWS;
    if (step < 1) step = 1;

    // Print one labelled bar for each sampled generation
    for (int row = 0; row < GRAPH_ROWS; row++) {

        int   genIdx = row * step;
        float val    = avgFitness[genIdx];
        int   barLen = static_cast<int>((val / maxFit) * GRAPH_WIDTH);

        cout << "Gen " << left << setw(5) << (genIdx + 1) << " | ";
        for (int b = 0; b < barLen; b++) cout << '#';
        cout << " " << fixed << setprecision(2) << val << "\n";
    }

    // Always display the final generation so the end result is never omitted
    float lastVal = avgFitness[totalGens - 1];
    int   lastBar = static_cast<int>((lastVal / maxFit) * GRAPH_WIDTH);
    cout << "Gen " << left << setw(5) << totalGens << " | ";
    for (int b = 0; b < lastBar; b++) cout << '#';
    cout << " " << fixed << setprecision(2) << lastVal << "\n";

    // Axis line with min, midpoint, and max scale labels below the chart
    cout << "         +-" << string(GRAPH_WIDTH, '-') << "\n";
    cout << "          0"
         << string(GRAPH_WIDTH / 2 - 1, ' ')
         << fixed << setprecision(1) << (maxFit / 2.0f)
         << string(GRAPH_WIDTH / 2 - 3, ' ')
         << maxFit << " energy\n";

}

// Print the best robot's genome as a formatted human-readable table
void PrintBestGenome(const int genome[NUM_GENES][5]) {
    // Mapping integer codes to short English labels makes the genome output
    // meaningful without requiring the reader to memorise the constant values.
    string senLabel[] = { "Empty", "Wall ", "Batt ", "Any  " };
    string actLabel[] = { "North", "South", "East ", "West ", "Rand " };

    cout << "  Gene  |  N      S      E      W    | Action\n";
    cout << string(48, '-') << "\n";

    for (int g = 0; g < NUM_GENES; g++) {
        cout << "  [" << setw(2) << (g + 1) << "]  |  "
             << senLabel[genome[g][0]] << "  "
             << senLabel[genome[g][1]] << "  "
             << senLabel[genome[g][2]] << "  "
             << senLabel[genome[g][3]] << "  | "
             << actLabel[genome[g][4]] << "\n";
    }

}

// Breed the top robot with DON_JUAN_PARTNERS random survivors, filling dead slots
void DonJuanBreed(int genomes[POP_SIZE][NUM_GENES][5], int halfPop, int &deadSlot) {
    // The robot at index 0 is the generation's top performer - the Don Juan.
    // It breeds with DON_JUAN_PARTNERS randomly chosen survivors from the top half,
    // and each resulting child overwrites one slot at the back of the dead half.
    // deadSlot is passed by reference so the caller always knows the next
    // available replacement index, preventing double-writes into already-filled slots.
    for (int p = 0; p < DON_JUAN_PARTNERS; p++) {

        // Pick a random survivor from the top half (skip index 0 - no self-breeding)
        int partnerIdx = RandRange(1, halfPop - 1);

        // Guard: do not write past the boundary between survivors and dead slots
        if (deadSlot < halfPop) break;

        // Breed the Don Juan with the chosen partner; place child in the dead zone
        BreedGenome(genomes[0], genomes[partnerIdx], genomes[deadSlot]);

        // Move the slot pointer so the next child does not overwrite this one
        deadSlot--;
    }

}

// Display the program greeting when the program first launches
void ProgramGreeting() {
    // Displayed at launch so the user understands what the program does
    // before simulation output begins scrolling.
    cout << "================================================\n";
    cout << "  Genetic Algorithm Robots  |  CISP 400\n";
    cout << "  Julian Barba              |  Final Project\n";
    cout << "------------------------------------------------\n";
    cout << "  Simulates " << POP_SIZE << " robots evolving over "
         << GEN_COUNT << " generations\n";
    cout << "  on a " << GRID_SIZE << "x" << GRID_SIZE
         << " grid. Robots collect batteries to survive.\n";
    cout << "  The fittest robots breed; the weakest are replaced.\n";
    cout << "  Watch fitness climb steadily as evolution works.\n";
    cout << "================================================\n\n";

}