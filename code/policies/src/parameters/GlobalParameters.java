package parameters;

/**
 * This class contains the main parameters used across this code.
 * 
 * @author nicolas.cabrera-malik
 *
 */
public class GlobalParameters {

	// Relative paths:
	
		/**
		 * Instance folder where the instances are stored
		 */
		public static final String INSTANCE_FOLDER = GlobalParametersReader.<String>get("INSTANCE_FOLDER", String.class);
		
		/**
		 * Folder in which all the results will be printed
		 */
		public static final String RESULT_FOLDER = GlobalParametersReader.<String>get("RESULT_FOLDER", String.class);
		
	// Precision:
		
		public static final int PRECISION = GlobalParametersReader.<Integer>get("PRECISION", Integer.class);
		public static final double DECIMAL_PRECISION = Math.pow(10, -PRECISION);

	// Experiment parameters:

		/**
		 * Seed for the current run (to allow for replication)
		 */
		public static int SEED = GlobalParametersReader.<Integer>get("SEED", Integer.class);
		
		/**
		 * Number of threads for the sampling phase. How many sampling functions will work in parallel.
		 */
		public static int THREADS = GlobalParametersReader.<Integer>get("THREADS", Integer.class);
		
		/**
		 * Should we print in console some information while we run the algorithm?
		 */
		public static final boolean PRINT_IN_CONSOLE = GlobalParametersReader.<String>get("PRINT_IN_CONSOLE", String.class).equals("false") ? false:true;
		
		/**
		 * Should we print in a txt file the pools?
		 */
		public static final boolean PRINT_POOLS_TO_FILE = GlobalParametersReader.<String>get("PRINT_POOLS_TO_FILE", String.class).equals("false") ? false:true;
		
		/**
		 * Should we print all the routing plans?
		 */
		public static final boolean PRINT_ALL_ROUTING_PLANS = GlobalParametersReader.<String>get("PRINT_ALL_ROUTING_PLANS", String.class).equals("false") ? false:true;
		
		/**
		 * Should we print the information of the current state to train a model?
		 */
		public static final boolean PRINT_INFO_FOR_MODEL = GlobalParametersReader.<String>get("PRINT_INFO_FOR_MODEL", String.class).equals("false") ? false:true;
		
		
	// Information of the policy selected by the user
		
		/**
		 * Offline policy: M: Minimize distance. P: Maximize potential. PS: Maximize potential and use all arcs.
		 */
		
		public static final String OFFLINE_POLICY = GlobalParametersReader.<String>get("OFFLINE_POLICY", String.class);
		
		/**
		 * Routing policy: MI: Intra route myopic. MS: Inter route myopic.  
		 */
		
		public static final String ROUTING_POLICY = GlobalParametersReader.<String>get("ROUTING_POLICY", String.class);
		
		/**
		 * Acceptance policy: G: greedy, R: Rollout, MK: Multiknapsack
		 */
		
		public static final String ACCEPTANCE_POLICY = GlobalParametersReader.<String>get("ACCEPTANCE_POLICY", String.class);
		
		/**
		 * Policy name: Initialization-Sampling-Assembler-Evaluator
		 */
		
		public static final String POLICY_NAME = GlobalParametersReader.<String>get("POLICY_NAME", String.class);
		
		/**
		 * Should we allow workers to depart multiple times from the depot?
		 */
		public static final boolean MULTI_TRIP_ALLOWED = GlobalParametersReader.<String>get("MULTI_TRIP_ALLOWED", String.class).equals("false") ? false:true;
		
		
	// POTENTIAL-BASED ROUTING POLICIES (PI and PS):
		
		/**
		 * Objective when updating the routing plan. SUM: sum of the potentials of the routes. 
		 * MIN: smallest potential among the workers.
		 */
		public static final String POTENTIAL_OBJECTIVE = GlobalParametersReader.<String>get("POTENTIAL_OBJECTIVE", String.class);
		
		/**
		 * Number of scenarios used to compute the potential of a route, also in the potential-based offline policy (P). 
		 */
		public static final int POTENTIAL_NUMBER_SCENARIOS = GlobalParametersReader.<Integer>get("POTENTIAL_NUMBER_SCENARIOS", Integer.class);
		
		// ROLLOUT PARAMETERS:
		
		
		/*
		 * Number of events to consider in the rollout procedure:
		 */
		
		public static int ROLLOUT_NUMBER_EVENTS = GlobalParametersReader.<Integer>get("ROLLOUT_NUMBER_EVENTS", Integer.class);
		
		/*
		 * Number of scenarios to consider in the rollout procedure:
		 */
		
		public static int ROLLOUT_NUMBER_SCENARIOS = GlobalParametersReader.<Integer>get("ROLLOUT_NUMBER_SCENARIOS", Integer.class);
		
		/*
		 * Threshold to reject a task due to the rollout/evaluator procedures
		 */
		
		public static int ROLLOUT_TRUST_THRESHOLD = GlobalParametersReader.<Integer>get("ROLLOUT_TRUST_THRESHOLD", Integer.class);
		

	// Main constraints:
		
		/**
		 * Driving speed in km/h
		 */

		public static double DRIVING_SPEED = GlobalParametersReader.<Double>get("DRIVING_SPEED", Double.class);
		
		/**
		 * Walking speed in km/h
		 */

		public static double WALKING_SPEED = GlobalParametersReader.<Double>get("WALKING_SPEED", Double.class);
		
		/**
		 * Fixed cost
		 */

		public static int FIXED_COST = GlobalParametersReader.<Integer>get("FIXED_COST", Integer.class);
		
		/**
		 * Variable cost
		 */

		public static int VARIABLE_COST = GlobalParametersReader.<Integer>get("VARIABLE_COST", Integer.class);
		
		/**
		 * Max walking distance between two points
		 */

		public static double MAX_WD_B2P = GlobalParametersReader.<Double>get("MAX_WD_B2P", Double.class);
		
		/**
		 * Time limit for each subtour
		 */

		public static int SUBTOUR_TIME_LIMIT = GlobalParametersReader.<Integer>get("SUBTOUR_TIME_LIMIT", Integer.class);
		
		/**
		 * Walking distance limit for each route
		 */

		public static double ROUTE_WALKING_DISTANCE_LIMIT = GlobalParametersReader.<Double>get("ROUTE_WALKING_DISTANCE_LIMIT", Double.class);
			
		/**
		 * Walking duration limit in minutes
		 */

		public static double ROUTE_DURATION_LIMIT = GlobalParametersReader.<Double>get("ROUTE_DURATION_LIMIT", Double.class);
		
		/**
		 * Parking time in minutes
		 */

		public static double PARKING_TIME_MIN = GlobalParametersReader.<Double>get("PARKING_TIME_MIN", Double.class);
		
		/**
		 * Number of workers
		 */

		public static int NUMBER_WORKERS = GlobalParametersReader.<Integer>get("NUMBER_WORKERS", Integer.class);
		
		
	// MSH  parameters:
	
	/**
	 * Maximum number of routes allowed in each pool
	 */
	public static int MSH_MAX_POOL_SIZE = GlobalParametersReader.<Integer>get("MSH_MAX_POOL_SIZE", Integer.class);
	
	/**
	 * Maximum number of iterations for the MSH
	 */
	public static int MSH_NUM_ITERATIONS = GlobalParametersReader.<Integer>get("MSH_NUM_ITERATIONS", Integer.class);
	
	/**
	 * Time limit for the sampling phase in seconds
	 */
	public static final int MSH_SAMPLING_TIME_LIMIT = GlobalParametersReader.<Integer>get("MSH_SAMPLING_TIME_LIMIT", Integer.class);
	
	/**
	 * Randomization factor (large value) for the tsp heuristics
	 */
	public static final int MSH_RANDOM_FACTOR_HIGH = GlobalParametersReader.<Integer>get("MSH_RANDOM_FACTOR_HIGH", Integer.class);
	
	/**
	 * Randomization factor (large value) for the tsp heuristics
	 */
	public static final int MSH_RANDOM_FACTOR_HIGH_RN = GlobalParametersReader.<Integer>get("MSH_RANDOM_FACTOR_HIGH_RN", Integer.class);
	
	/**
	 * Randomization factor (small value) for the tsp heuristics
	 */
	public static final int MSH_RANDOM_FACTOR_LOW = GlobalParametersReader.<Integer>get("MSH_RANDOM_FACTOR_LOW", Integer.class);
	
	/**
	 * Time limit for the assembly phase when building the initial solution seconds
	 */
	public static final int MSH_ASSEMBLY_TIME_LIMIT = GlobalParametersReader.<Integer>get("MSH_ASSEMBLY_TIME_LIMIT", Integer.class);
	
	/**
	 * Time limit for the assembly phase when reoptimizing the solution
	 */
	public static final int MSH_ASSEMBLY_TIME_REOPT_LIMIT = GlobalParametersReader.<Integer>get("MSH_ASSEMBLY_TIME_REOPT_LIMIT", Integer.class);
	
}
