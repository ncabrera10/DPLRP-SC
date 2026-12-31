package parameters;


/**
 * This class contains the main parameters for the MSH algorithm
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
		
	// Main constraints:
		
		/**
		 * Driving speed in km/h
		 */

		public static int DRIVING_SPEED = GlobalParametersReader.<Integer>get("DRIVING_SPEED", Integer.class);
		
		/**
		 * Walking speed in km/h
		 */

		public static int WALKING_SPEED = GlobalParametersReader.<Integer>get("WALKING_SPEED", Integer.class);
		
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
		 * Branch and price: branch first on serving a request or not, then on arcs (false: arcs first)
		 */

		public static boolean BRANCH_ON_SERVICE_FIRST = GlobalParametersReader.<Boolean>get("BRANCH_ON_SERVICE_FIRST", Boolean.class);
		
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
		
		
		/**
		 * Parking time in minutes
		 */

		public static double DEMAND_PERCENTAGE_TO_SERVE = GlobalParametersReader.<Double>get("DEMAND_PERCENTAGE_TO_SERVE", Double.class);
		
		// Column generation iterations:
		
			/**
			 * Maximum number of paths to add at every iteration
			 */
			
			public static int MAX_PATHS_PER_ITERATION = GlobalParametersReader.<Integer>get("MAX_PATHS_PER_ITERATION", Integer.class);
				
	// PULSE:	
		
		/**
		 * Number of threads for the MT pulse
		 */
		public static int PULSE_NUM_THREADS = GlobalParametersReader.<Integer>get("PULSE_NUM_THREADS", Integer.class);
	
		/**
		 * Time limit to stop the exact pulse..(heuristically)
		 */
		
		public static double TIME_LIMIT_PULSE_SEC = GlobalParametersReader.<Double>get("TIME_LIMIT_PULSE_SEC", Double.class);
		
		/**
		 * Bound step for the bounding procedure of the pulse
		 */
		public static int BOUND_STEP_PULSE = GlobalParametersReader.<Integer>get("BOUND_STEP_PULSE", Integer.class);
		
		/**
		 * Lower time for the bounding procedure of the pulse
		 */
		public static int BOUND_LOWER_TIME_PULSE = GlobalParametersReader.<Integer>get("BOUND_LOWER_TIME_PULSE", Integer.class);

		/**
		 * Lower time for the bounding procedure of the pulse
		 */
		public static double BOUND_LOWER_TIME_PULSE_FRAC = GlobalParametersReader.<Double>get("BOUND_LOWER_TIME_PULSE_FRAC",Double.class);

		
		// Branch and price:
		
			/**
			 * Time limit for the Branch and price procedure
			 */
			
			public static int BAP_TIME_LIMIT_SEC = GlobalParametersReader.<Integer>get("BAP_TIME_LIMIT_SEC", Integer.class);

		
		// Subset row inequalities parameters:

			/**
			 * Should we use the subset row inequalities cuts?
			 */
			public static boolean USE_SUBSET_ROW_INEQ = GlobalParametersReader.<String>get("USE_SUBSET_ROW_INEQ", String.class).equals("false") ? false:true;
			
			/**
			 * Maximum number of subset row inequalities per iteration
			 */
			
			public static int MAX_SUBSET_ROW_INEQ_PERITER = GlobalParametersReader.<Integer>get("MAX_SUBSET_ROW_INEQ_PERITER", Integer.class);
			
			/**
			 * Maximum number of subset row inequalities per customer to be added per iteration
			 */
			
			public static int MAX_SUBSET_ROW_INEQ_PERCUSTOMER = GlobalParametersReader.<Integer>get("MAX_SUBSET_ROW_INEQ_PERCUSTOMER", Integer.class);
			
			/**
			 * Minimum violation of the subset row inequalities
			 */
			
			public static double MIN_SUBSET_ROW_INEQ_VIOL = Double.parseDouble(GlobalParametersReader.<String>get("MIN_SUBSET_ROW_INEQ_VIOL", String.class));
			
			/**
			 * Maximum number of cuts on the root node
			 */
			
			public static int MAX_SUBSET_ROW_INEQ_ROOTNODE = GlobalParametersReader.<Integer>get("MAX_SUBSET_ROW_INEQ_ROOTNODE", Integer.class);
			
	// MSH  parameters:
	
	/**
	 * Maximum number of routes allowed in each pool
	 */
	public static final int MSH_MAX_POOL_SIZE = GlobalParametersReader.<Integer>get("MSH_MAX_POOL_SIZE", Integer.class);
	
	/**
	 * Maximum number of iterations for the MSH
	 */
	public static final int MSH_NUM_ITERATIONS = GlobalParametersReader.<Integer>get("MSH_NUM_ITERATIONS", Integer.class);
	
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
	 * Time limit for the assembly phase in seconds
	 */
	public static final int MSH_ASSEMBLY_TIME_LIMIT = GlobalParametersReader.<Integer>get("MSH_ASSEMBLY_TIME_LIMIT", Integer.class);
	
}
