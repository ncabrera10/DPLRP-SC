package pricingProblem;

import java.util.ArrayList;
import java.util.Enumeration;
import java.util.Hashtable;
import columnGeneration.Master;
import dataStructures.Arc;
import dataStructures.CustomerNode;
import dataStructures.GraphManager;
import com.gurobi.gurobi.GRBException;
import parameters.GlobalParameters;


/**
 * This is the main class to run the auxiliary problem. It coordinates the pulse.
 * @author nick0
 *
 */
public class PricingProblem_Handler {

	/**
	 * Primal bound
	 */
	
	private static double primalBound;
	
	/**
	 * Number of paths found so far
	 */
	
	private static int numPaths;
	
	/**
	 * Boolean indicator: can we stop the pulse now? (Heuristically)
	 */
	
	private static boolean stop;
	
	/**
	 * Boolean indicator: can we stop the pulse now? (Heuristically)
	 */
	
	private static boolean wasSolvedToOptimality;
	
	/**
	 * Store the initial time:
	 */
	
	private static double ITime;
	
	/**
	 * Time to prune harder: 0:prunes a lot more !
	 */
	
	private static int pruneHarder;
	
	/**
	 * Pulse time limit in seconds (if already found a solution with negative reduced cost)
	 */
	
	private static double timeLimitPulse;
	
	
	//For the subset row inequalities:
	
	private static Hashtable<String,Integer> numVecesSubsetRowIneq;
	private static Hashtable<String,Integer> numVecesSubsetRowIneqMT;
	
	/**
	 * This method creates an instance of a pulse handler (The auxiliary problem)
	 * @throws GRBException 
	 * @throws InterruptedException 
	 */
	
	public PricingProblem_Handler() throws GRBException, InterruptedException {
		
		// Initialize key variables:
		
		setStop(false);
		setWasSolvedToOptimality(false);
		setTimeLimitPulse((double) GlobalParameters.TIME_LIMIT_PULSE_SEC);
		setPruneHarder(1);
		setPrimalBound(0.0);
		GraphManager.PrimalBound = Master.getDuals_maximumWorkConstr();
		GraphManager.overallBestCost = Master.getDuals_maximumWorkConstr();

		// Subset row inequalities:
		
		numVecesSubsetRowIneq = new Hashtable<String,Integer>();
		numVecesSubsetRowIneqMT = new Hashtable<String,Integer>();
					
		// For the cuts:
		
		Enumeration<Integer> e = Master.getDuals_subset().keys();

        while (e.hasMoreElements()) {
 
            int key = e.nextElement();
            
            numVecesSubsetRowIneq.put(""+key, 0);
            
            for(int i=0;i<GlobalParameters.PULSE_NUM_THREADS+1;i++) {
            	numVecesSubsetRowIneqMT.put(key+"-"+i, 0);
            	
            }
            
        }
        
		// Reset the number of paths
		
		setNumPaths(0);
		
		// Update arc reduced costs
		
		updateReducedCosts();
		
		// Resets the final node:
		
		GraphManager.end_depot.reset();
	
		// Run the leveled pulse algorithm:
		
		runLeveledPulse();
	
		
	}
	
	/**
	 * This method calculates the reduced cost of an arc
	 * @param duals
	 */
	public void updateReducedCosts() {
			
		// Arcs in the second graph:
		
		for(Arc arc : GraphManager.arcs.values()) {
			if(arc.getT_mode() == 1) {
				
				if(arc.getTail() instanceof CustomerNode) {
					
					if(arc.getTail().type.equals("OnDemand")) {
						arc.setReduced_cost(-arc.getTail().reward-Master.getDuals_serveCustomersConstr().get(arc.getTail().id));
						arc.setSort_criteria(arc.getCost()-Master.getDuals_serveCustomersConstr().get(arc.getTail().id));
					}else {
						arc.setReduced_cost(0-Master.getDuals_serveCustomersConstr().get(arc.getTail().id));
						arc.setSort_criteria(arc.getCost()-Master.getDuals_serveCustomersConstr().get(arc.getTail().id));
					}
					
				}else {
					arc.setSort_criteria(arc.getDistance());
					arc.setReduced_cost(0.0);
					
				}
				
				
			}
			
			if(arc.getT_mode() == 2) {
				
				if(arc.getTail() instanceof CustomerNode) {
					
					if(arc.getTail().type.equals("OnDemand")) {
						arc.setReduced_cost(-arc.getTail().reward-Master.getDuals_serveCustomersConstr().get(arc.getTail().id));
					}else {
						arc.setReduced_cost(0.0-Master.getDuals_serveCustomersConstr().get(arc.getTail().id) );
					}
				}else {
					
					arc.setReduced_cost(0.0);
					
				}
				if(arc.getHead() instanceof CustomerNode) {
					arc.setSort_criteria(arc.getDistance());
				}else {
					arc.setSort_criteria(arc.getDistance());
				}
			}
			
		}
		
		// Calculate the naive dual bound:
		
		GraphManager.calNaiveDualBound();									// Calculate a naive lower bound
		
	}
	
	/**
	 * This method resets the nodes:
	 */
	
	public void resetNodes() {
		
		for(CustomerNode node : GraphManager.customer_nodes) {
			
			node.firstTime = true;
			node.firstTime_drive = true;
			node.firstTime_walk = true;
		
		}
		
		
		GraphManager.start_depot.firstTime = true;
		GraphManager.start_depot.firstTime_drive = true;
		GraphManager.start_depot.firstTime_walk = true;
		
	
	}
	
	/**
	 * This method resets the graph manager key attributes
	 */
	public void resetGraphManager() {
		
		GraphManager.visited = new int[GraphManager.number_customers+1];
		GraphManager.visitedMT = new int[GraphManager.number_customers+1][GlobalParameters.PULSE_NUM_THREADS+1];
	
		GraphManager.boundsMatrix= new double [GraphManager.number_customers+1][(int) Math.ceil((double)GlobalParameters.ROUTE_DURATION_LIMIT/GlobalParameters.BOUND_STEP_PULSE)+1];
		GraphManager.bestCost = new double [GraphManager.number_customers+1];
		
		for(int i = 0;i < GraphManager.number_customers+1;i++) {
			GraphManager.bestCost[i] = Double.POSITIVE_INFINITY;

		}
		
		GraphManager.timeIncumbent = 0;
		GraphManager.timeIndex = 0;
		GraphManager.overallBestCost = Master.getDuals_maximumWorkConstr();
		GraphManager.PrimalBound = Master.getDuals_maximumWorkConstr();
		
	}
	
	/**
	 * This method resets the graph manager key attributes
	 */
	public static void resetStructuresBounding() {
		
		for(int i = 0;i < GraphManager.number_customers+1;i++) {
			GraphManager.bestCost[i] = Double.POSITIVE_INFINITY;
		}
		
		for(int i = 0;i < GraphManager.number_customers+1;i++) {
			for(int j = 0;j<(int) Math.ceil((double)GlobalParameters.ROUTE_DURATION_LIMIT/GlobalParameters.BOUND_STEP_PULSE)+1;j++) {
				GraphManager.boundsMatrix[i][j] = 0.0;
			}
			
		}
		
		GraphManager.overallBestCost = Master.getDuals_maximumWorkConstr();
		
	}
	
	//Pulse functions:
	
	/**
	 * This method runs the bounding procedure with or without walking arcs
	 * @param type 1: with walking arcs 2:without walking arcs
	 * @throws GRBException 
	 */
	public static void runBoundingProcedureDriving() throws GRBException {

		
		GraphManager.timeIncumbent=GlobalParameters.ROUTE_DURATION_LIMIT;				// Capture the depot upper time window
		int lowerTimeLimit = GlobalParameters.BOUND_LOWER_TIME_PULSE; 											// Lower time (resource) limit to stop the bounding procedure. For 100-series we used 50 and for 200-series we used 100;		
		int timeIndex=0;													// Index to store the bounds
		
		while(GraphManager.timeIncumbent>=lowerTimeLimit){					// Check the termination condition
			
			timeIndex=(int) Math.ceil((GraphManager.timeIncumbent/GlobalParameters.BOUND_STEP_PULSE));		// Calculate the current index
			
			for (CustomerNode node : GraphManager.customer_nodes) {		
				
				double[] weights = new double[8];
				weights[0] = 0.0; // Reduced cost
				weights[1] = 0.0; // Cost
				weights[2] = GraphManager.timeIncumbent; // Time
				weights[3] = 0.0; // Load
				weights[4] = 0.0; // Waiting time
				weights[5] = 0.0; // Walking distance
				weights[6] = 0.0; // Subtour time 
				weights[7] = 0.0; // Number of on-demand tasks served
			
				node.pulseBound_driving(weights,new ArrayList<Integer>(),new ArrayList<String>(),node.id); 	// Solve an ESPPRC for all nodes given the time incumbent 
			
				
				GraphManager.boundsMatrix[node.id][timeIndex]=GraphManager.bestCost[node.id];				// Store the best cost found for each node into the bounds matrix	
				//System.out.println(node.id+" - "+timeIndex+" - "+GraphManager.timeIncumbent+" - "+GraphManager.bestCost[node.id]);
			}
		
			GraphManager.overallBestCost=GraphManager.PrimalBound;					// Store the best cost found over all the nodes
			GraphManager.timeIncumbent-=GlobalParameters.BOUND_STEP_PULSE;						// Update the time incumbent
			GraphManager.timeIndex = timeIndex;										// Update the last index done
			
		}
		
		GraphManager.timeIncumbent += GlobalParameters.BOUND_STEP_PULSE; 				// Set time incumbent to the last value solved
		GraphManager.PrimalBound = Master.getDuals_maximumWorkConstr();										// Reset the primal bound
		
	}
	
	/**
	 * This method runs the bounding procedure with or without walking arcs
	 * @param type 1: with walking arcs 2:without walking arcs
	 * @throws GRBException 
	 */
	public static void runBoundingProcedureWithLoops() throws GRBException {

		
		GraphManager.timeIncumbent=GlobalParameters.ROUTE_DURATION_LIMIT;				// Capture the depot upper time window
		int lowerTimeLimit = GlobalParameters.BOUND_LOWER_TIME_PULSE; 											// Lower time (resource) limit to stop the bounding procedure. For 100-series we used 50 and for 200-series we used 100;		
		int timeIndex=0;													// Index to store the bounds
		
		while(GraphManager.timeIncumbent>=lowerTimeLimit){					// Check the termination condition
			
			timeIndex=(int) Math.ceil((GraphManager.timeIncumbent/GlobalParameters.BOUND_STEP_PULSE));		// Calculate the current index
			
			for (CustomerNode node : GraphManager.customer_nodes) {		
				
				double[] weights = new double[8];
				weights[0] = 0.0; // Reduced cost
				weights[1] = 0.0; // Cost
				weights[2] = GraphManager.timeIncumbent; // Time
				weights[3] = 0.0; // Load
				weights[4] = 0.0; // Waiting time
				weights[5] = 0.0; // Walking distance
				weights[6] = 0.0; // Subtour time 
				weights[7] = 0.0; // Number of on-demand tasks served
				
				GraphManager.visited[0] = 1;
				node.pulseBound(weights,new ArrayList<Integer>(),new ArrayList<String>(),node.id); 	// Solve an ESPPRC for all nodes given the time incumbent 
				
				//System.out.println(node.id+" - "+GraphManager.timeIncumbent+" - "+GraphManager.bestCost[node.id]);
				GraphManager.boundsMatrix[node.id][timeIndex]=GraphManager.bestCost[node.id];				// Store the best cost found for each node into the bounds matrix	
				GraphManager.visited[0] = 0;
			}
			

			GraphManager.overallBestCost=GraphManager.PrimalBound;					// Store the best cost found over all the nodes
			GraphManager.timeIncumbent-=GlobalParameters.BOUND_STEP_PULSE;			// Update the time incumbent
			GraphManager.timeIndex = timeIndex;										// Update the last index done
			
		}
		
		GraphManager.timeIncumbent += GlobalParameters.BOUND_STEP_PULSE; 				// Set time incumbent to the last value solved
		GraphManager.PrimalBound = Master.getDuals_maximumWorkConstr();										// Reset the primal bound
		
	}
	
	/**
	 * This method runs the pulse
	 * @throws GRBException
	 * @throws InterruptedException 
	 */
	public void runPulseDriving() throws GRBException, InterruptedException {
		
		//calculateReducedCostTest();
		
		// Initialize key components:
		
		setStop(false);
		setTimeLimitPulse((double) GlobalParameters.TIME_LIMIT_PULSE_SEC);
		setPruneHarder(1);
		
		// Run the bounding procedure
		//System.out.println("StartedBounding");

		runBoundingProcedureDriving();
		//System.out.println("Bounding");

		// Run the pulse
		
		setITime((double) System.nanoTime());
		//System.out.println("Go pulse");

		GraphManager.start_depot.pulseMT_driving(new double[9],new ArrayList<Integer>(),new ArrayList<String>(),0); 	// Run the pulse procedure on the source node
		
		
		// Reset the nodes
		
		resetNodes();
						
		// Reset the graph manager 
						
		resetGraphManager();
				
	}
	
	/**
	 * This method runs the pulse
	 * @throws GRBException
	 * @throws InterruptedException 
	 */
	public void runPulseWithLoops() throws GRBException, InterruptedException {
		
		// Initialize key components:
		
			setStop(false);
			setTimeLimitPulse((double) GlobalParameters.TIME_LIMIT_PULSE_SEC);
			setPruneHarder(1);
			
			// Run the bounding procedure
			//System.out.println("StartedBoundingLoops");

			runBoundingProcedureWithLoops();
			//System.out.println("BoundingLoops");
			
		// Calculate the reduced cost of a path we know:
			
			//calculateReducedCostTest();
			
		// Run the pulse
		
		setITime((double) System.nanoTime());
		GraphManager.start_depot.pulseMT(new double[9],new ArrayList<Integer>(),new ArrayList<String>(),0); 	// Run the pulse procedure on the source node
		
		// Reset the nodes
		
		resetNodes();
						
		// Reset the graph manager 
						
		resetGraphManager();
				
	}
	
	/**
	 * This method is just for testing purposes:
	 */
	public void calculateReducedCostTest() {
		
		/**
		// Worker 4
	
		System.out.println(GraphManager.arcs_g2.get("0-24").getReduced_cost());
		System.out.println(GraphManager.arcs_g2.get("24-27").getReduced_cost());
		System.out.println(GraphManager.arcs_g2.get("27-26").getReduced_cost());
		System.out.println(GraphManager.arcs_g2.get("26-18").getReduced_cost());
		System.out.println(GraphManager.arcs_g2.get("18-16").getReduced_cost());
		System.out.println(GraphManager.arcs_g2.get("16-14").getReduced_cost());
		System.out.println(GraphManager.arcs_g2.get("14-17").getReduced_cost());
		System.out.println(GraphManager.arcs_g2.get("17-10").getReduced_cost());
		System.out.println(GraphManager.arcs_g2.get("10-8").getReduced_cost());
		System.out.println(GraphManager.arcs_g2.get("8-51").getReduced_cost());
		System.out.println(GraphManager.arcs_g1.get("0-1-1").getReduced_cost());
		System.out.println(GraphManager.arcs_g1.get("0-9-1").getReduced_cost());
		System.out.println("***");
		System.out.println(GraphManager.arcs_g2.get("0-24").getCost());
		System.out.println(GraphManager.arcs_g2.get("24-27").getCost());
		System.out.println(GraphManager.arcs_g2.get("27-26").getCost());
		System.out.println(GraphManager.arcs_g2.get("26-18").getCost());
		System.out.println(GraphManager.arcs_g2.get("18-16").getCost());
		System.out.println(GraphManager.arcs_g2.get("16-14").getCost());
		System.out.println(GraphManager.arcs_g2.get("14-17").getCost());
		System.out.println(GraphManager.arcs_g2.get("17-10").getCost());
		System.out.println(GraphManager.arcs_g2.get("10-8").getCost());
		System.out.println(GraphManager.arcs_g2.get("8-51").getCost());
		System.out.println(GraphManager.arcs_g1.get("0-1-1").getCost());
		System.out.println(GraphManager.arcs_g1.get("0-9-1").getCost());
		//System.exit(0);
		 * 
		 * 
		 * 
		 */
		
		/**System.out.println(GraphManager.arcs_g2.get("0-5").getReduced_cost());
		System.out.println(GraphManager.arcs_g2.get("5_17").getReduced_cost());
		System.out.println(GraphManager.arcs_g2.get("17_5").getReduced_cost());
		System.out.println(Master.getDuals_serveCustomersConstr().get(5));
		System.out.println(GraphManager.arcs_g2.get("5-26").getReduced_cost());
		System.out.println(GraphManager.arcs_g1.get("0-4-1").getReduced_cost());
		System.out.println("---");
		System.out.println(GraphManager.arcs_g2.get("0-5").getCost());
		System.out.println(GraphManager.arcs_g2.get("5_17").getCost());
		System.out.println(GraphManager.arcs_g2.get("17_5").getCost());
		System.out.println(GraphManager.arcs_g2.get("5-26").getCost());
		*/
		/**
		System.out.println(GraphManager.arcs_g2.get("0-13").getReduced_cost());
		System.out.println(GraphManager.arcs_g2.get("13-17").getReduced_cost());
		System.out.println(GraphManager.arcs_g2.get("17-18").getReduced_cost());
		System.out.println(GraphManager.arcs_g2.get("18-19").getReduced_cost());
		System.out.println(GraphManager.arcs_g2.get("19-16").getReduced_cost());
		System.out.println(GraphManager.arcs_g2.get("16_14").getReduced_cost());
		System.out.println(GraphManager.arcs_g2.get("14_16").getReduced_cost());
		System.out.println(Master.getDuals_serveCustomersConstr().get(16));
		System.out.println(GraphManager.arcs_g2.get("16-23").getReduced_cost());
		System.out.println(GraphManager.arcs_g2.get("23-22").getReduced_cost());
		System.out.println(GraphManager.arcs_g2.get("22-21").getReduced_cost());
		System.out.println(GraphManager.arcs_g2.get("21-26").getReduced_cost());
		System.out.println(GraphManager.arcs_g1.get("0-1-1").getReduced_cost());
		
		System.out.println(GraphManager.arcs_g2.get("0-13").getCost());
		System.out.println(GraphManager.arcs_g2.get("13-17").getCost());
		System.out.println(GraphManager.arcs_g2.get("17-18").getCost());
		System.out.println(GraphManager.arcs_g2.get("18-19").getCost());
		System.out.println(GraphManager.arcs_g2.get("19-16").getCost());
		System.out.println(GraphManager.arcs_g2.get("16_14").getCost());
		System.out.println(GraphManager.arcs_g2.get("14_16").getCost());
		
		System.out.println(GraphManager.arcs_g2.get("16-23").getCost());
		System.out.println(GraphManager.arcs_g2.get("23-22").getCost());
		System.out.println(GraphManager.arcs_g2.get("22-21").getCost());
		System.out.println(GraphManager.arcs_g2.get("21-26").getCost());
		System.out.println(GraphManager.arcs_g1.get("0-1-1").getCost());
		*/
		
	}
	
	
	/**
	 * This method runs the pulse by levels
	 * @throws GRBException
	 * @throws InterruptedException
	 */
	public void runLeveledPulse()throws GRBException, InterruptedException {
		
		//1. Run pulse with only driving arcs:

			this.runPulseDriving();
			
		//2. Run pulse with only walking arcs:
			
			//if(numPaths == 0 && DataHandler.dT > 0) {
				
				//this.runPulseWalking();
				
			//}
			
		//3. Run pulse by allowing walking arcs:
		
			if(GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT > 0 && GlobalParameters.MAX_WD_B2P > 0) {
				
				if(numPaths == 0) {
					
					this.runPulseWithLoops();
					
					if(!stop) {
						wasSolvedToOptimality = true;
					}else {
						wasSolvedToOptimality = false;
					}
				}else {
					wasSolvedToOptimality = false;
				}
				
				
			}else {
				
				if(!stop) {
					wasSolvedToOptimality = true;
				}else {
					wasSolvedToOptimality = false;
				}
			}
		
		
		
	}
	
	
	
	
	
	// ----------------------------------Auxiliary methods----------------------------------------
	
	
	/**
	 * @return the numVecesSubsetRowIneq
	 */
	public static Hashtable<String, Integer> getNumVecesSubsetRowIneq() {
		return numVecesSubsetRowIneq;
	}

	/**
	 * @param numVecesSubsetRowIneq the numVecesSubsetRowIneq to set
	 */
	public static void setNumVecesSubsetRowIneq(Hashtable<String, Integer> numVecesSubsetRowIneq) {
		PricingProblem_Handler.numVecesSubsetRowIneq = numVecesSubsetRowIneq;
	}

	/**
	 * @return the numVecesSubsetRowIneqMT
	 */
	public static Hashtable<String, Integer> getNumVecesSubsetRowIneqMT() {
		return numVecesSubsetRowIneqMT;
	}

	/**
	 * @param numVecesSubsetRowIneqMT the numVecesSubsetRowIneqMT to set
	 */
	public static void setNumVecesSubsetRowIneqMT(Hashtable<String, Integer> numVecesSubsetRowIneqMT) {
		PricingProblem_Handler.numVecesSubsetRowIneqMT = numVecesSubsetRowIneqMT;
	}

	public static int getNumPaths() {
		return numPaths;
	}

	public static void setNumPaths(int numPaths) {
		PricingProblem_Handler.numPaths = numPaths;
	}

	public static boolean isStop() {
		return stop;
	}

	public static void setStop(boolean stop) {
		PricingProblem_Handler.stop = stop;
	}

	public static boolean isWasSolvedToOptimality() {
		return wasSolvedToOptimality;
	}

	public static void setWasSolvedToOptimality(boolean wasSolvedToOptimality) {
		PricingProblem_Handler.wasSolvedToOptimality = wasSolvedToOptimality;
	}

	public static double getITime() {
		return ITime;
	}

	public static void setITime(double iTime) {
		ITime = iTime;
	}

	public static int getPruneHarder() {
		return pruneHarder;
	}

	public static void setPruneHarder(int pruneHarder) {
		PricingProblem_Handler.pruneHarder = pruneHarder;
	}

	public static double getTimeLimitPulse() {
		return timeLimitPulse;
	}

	public static void setTimeLimitPulse(double timeLimitPulse) {
		PricingProblem_Handler.timeLimitPulse = timeLimitPulse;
	}

	public static double getPrimalBound() {
		return primalBound;
	}

	public static void setPrimalBound(double primalBound) {
		PricingProblem_Handler.primalBound = primalBound;
	}
	
	
}
