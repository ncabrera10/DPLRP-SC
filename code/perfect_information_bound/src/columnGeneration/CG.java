package columnGeneration;

import java.util.Hashtable;
import org.jorlib.frameworks.columnGeneration.model.ModelInterface;
import dataStructures.GraphManager;

/**
 * Define a CG model
 * @author nicolas.cabrera-malik
 *
 */

public final class CG implements ModelInterface{

	/** Small class defining the project (dataModel) **/

	
	// Branching:
	
	/**
	 * Current forbidden arcs
	 */
	public static Hashtable<String,Integer> forbiddenArcs = new Hashtable<String,Integer>();
	
	/**
	 * Current fixed arcs
	 */
	public static Hashtable<String,Integer> fixedArcs = new Hashtable<String,Integer>();
	
	/**
	 * Current removed arcs
	 */
	public static Hashtable<String,Integer> removedArcs = new Hashtable<String,Integer>();
	
	/**
	 * Number of BAP nodes explored
	 */
	
	public static int numBAPnodes;
	
	/**
	 * Number of cuts added at a certain BAP node
	 */
	public static int cutIterationAtCurrentBAPNode; //How many times have we added cuts on this BAP node
	
	/**
	 * Current BAP node ID
	 */
	public static int bapNodeID;
	
	/**
	 * Father BAP node ID
	 */
	public static int bapParentNodeID;
	
	/**
	 * Current depth of the BAP node
	 */
	public static int bapDepthNode;

	/**
	 * Are we still working at the root node?
	 */
	public static boolean stillAtTheRootNode;
	
	
	// Cuts:
	
	/**
	 * Number of inequalities considered so far
	 */
	public static int numInequalities;
	
	/**
	 * Number of cuts added
	 */
	public static int numCutsAdded;
	
	// Column generation:
	
	/**
	 * Number of columns added so far
	 */
	public static int numColumns;
	
	/**
	 * Number of columns on the initialization step
	 */
	
	public static int numColumns_iniStep;
	
	/**
	 * Number of times the pricing was solved to optimality
	 */
	public static int number_pricing_solvedToOptimality;
	
	/**
	 * Initial time for the BAP
	 */
	public static Double ITime = (double) System.nanoTime();
	
	/**
	 * Number of column generation iterations
	 */
	public static int cgIteration;
	
	/**
	 * Array that stores the number of times an arc has been forbidden in the current branch
	 */
	public static int[][][] isForbidden = new int[GraphManager.number_customers+2][GraphManager.number_customers+2][2]; //Takes a value of 0 for allowed arcs 
	
	/**
	 * Computational time spend on the master problem
	 */
	
	public static double time_on_master;
	
	/**
	 * Computational time spend on the pricing problem
	 */
	
	public static double time_on_pricing;
	
	/**
	 * Lower bound at the root node
	 */
	public static double lowerBound_rootNode;
	
	//Statistics of the final solution:
	
	public static int number_of_outsourced;
	
	/**
	 * Number of routes
	 */
	public static int number_of_routes;
	
	/**
	 * Average number of customer per route
	 */
	public static double avg_number_of_customers_per_route;
	
	/**
	 * Average walking distance per route
	 */
	public static double avg_distance_per_route;
	
	/**
	 * Max walking distance per route
	 */
	public static double max_distance_per_route;
	
	/**
	 * Average number of loops per route
	 */
	public static double avg_loops_per_route;
	
	/**
	 * Number of paths found by the pulse
	 */
	public static int number_columns_pulse;
	
	/**
	 * Number of times the pricing problem was solved by the pulse:
	 */
	
	public static int number_pricing_byPulse;

	
	@Override
	public String getName() {
		return "DPLRP";
	}
}

