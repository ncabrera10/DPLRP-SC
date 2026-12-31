package dataStructures;

import java.util.ArrayList;
import java.util.HashMap;
import parameters.GlobalParameters;

public class GraphManager {

	// Attributes for storing the network:
	
	/**
	 * List containing the source depot and the customer nodes:
	 */
	public static Node[] nodes;
	
	/**
	 * List containing all the customer nodes:
	 */
	public static ArrayList<CustomerNode> customer_nodes;
	
	/**
	 * Number of customer nodes
	 */
	public static int number_customers;
	
	/**
	 * Number of workers
	 */
	public static int number_of_workers;
	
	/**
	 * Reference to the end depot node
	 */
	public static EndDepot end_depot;
	
	/**
	 * Reference to the source node
	 */
	public static StartDepot start_depot;
	
	/**
	 * List of arcs
	 */
	public static HashMap<String,Arc> arcs;
	
	
	// Attributes we store for the pulse algorithm: --------------------------------------
	
	// Bounding procedure
	
	/**
	 * Binary indicator for detecting cycles in the bounding stage
	 */
	public static int[] visited;
	
	/**
	 * Binary indicator for detecting cycles one for each thread
	 */
	public static int[][] visitedMT;
	
	/**
	 *  Primal bound updated through the execution of the algorithm
	 */
	public static double PrimalBound;
	
	/**
	 * Naive dual bound 
	 */
	public static double naiveDualBound;
	
	/**
	 * Bounds matrix
	 */
	public static double[][] boundsMatrix;
	
	/**
	 * Last index for the bounds matrix
	 */
	public static int timeIndex;
	
	/**
	 * Best cost found for each node at each iteration of the bounding stage
	 */
	public static double[] bestCost;
	
	/**
	 * Overall best cost found at each iteration of the bounding stage
	 */
	public static double overallBestCost;
	
	/**
	 * Time incumbent for the bounding stage
	 */
	public static double timeIncumbent;

	// Main methods:
	
	/**
	 * This method generates a new Graph Manager
	 */
	public GraphManager() {
		
		customer_nodes = new ArrayList<CustomerNode>();
		arcs = new HashMap<String,Arc>();

	}
	
	/**
	 * This method initializes key attributes of this class, once all the nodes have been added
	 */
	public static void initializeGraphManager() {
		
		// General constants:
		
		number_customers = customer_nodes.size();
		
		visited = new int[number_customers+1];
		visitedMT = new int[number_customers+1][GlobalParameters.PULSE_NUM_THREADS+1];
		boundsMatrix = new double [number_customers+1][(int) Math.ceil(GlobalParameters.ROUTE_DURATION_LIMIT/GlobalParameters.BOUND_STEP_PULSE)+1];

		bestCost = new double [number_customers+1];
		for(int i=1; i<number_customers+1; i++){
			bestCost[i] = Double.POSITIVE_INFINITY;
		}
		
		PrimalBound = 0;
		overallBestCost = 0;
		
		
		nodes = new Node[number_customers+2];
		nodes[0] = (start_depot);
		for(CustomerNode node:customer_nodes) {
			nodes[node.id] = node;
		}
	}
	
	/**
	 * This method finds the best arc regarding the cost/time ratio
	 */
	public static void  calNaiveDualBound() {
		
		/**if(GlobalParameters.MAX_WD_B2P == 0) { //&&  WSRP.numInequalities == 0 && 

			GraphManager.naiveDualBound=Double.POSITIVE_INFINITY;
			for(Arc arc : arcs.values()) {
				if(arc.getTime() != 0 && arc.getReduced_cost() / (arc.getTime()+ arc.getTail().service) <= GraphManager.naiveDualBound) {
					GraphManager.naiveDualBound = arc.getReduced_cost() / (arc.getTime()+ arc.getTail().service);
				}
			}
			
			
		}
		else {
		*/
			GraphManager.naiveDualBound=Double.NEGATIVE_INFINITY;
		
	}
}
