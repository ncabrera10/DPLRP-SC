package split;

import java.util.ArrayList;

import core.DistanceMatrix;
import core.Insertor;
import core.JVRAEnv;
import core.Route;
import core.RouteAttribute;
import core.Solution;
import core.VRPSolution;
import parameters.GlobalParameters;


/**
 * This class implements a sampling function that tries to insert the new on demand task
 * on a new route departing from the depot. This is only used for the "idle" workers.
 * 
 */
public class InsertorConditionalIdle implements Insertor{

	/**
	 * The distance matrix
	 */
	private final DistanceMatrix driving_distances;
	
	/**
	 * The driving times matrix
	 */
	private final DistanceMatrix driving_times;
	
	
	/**
	 * The walking times matrix
	 */
	private final DistanceMatrix walking_times;
	
	/**
	 * Time limit for the route (considering what the worker already did!)
	 */
	private final double route_duration_limit;
	
	/**
	 * Time available for walking
	 */
	private final double route_walkdist_limit;
	
	/**
	 * The service times for each node
	 */
	private final ArrayList<Double> service_times;
	
	/**
	 * The id's of the nodes that have not been accepted
	 */
	private final ArrayList<Integer> not_accepted_ids;
	
	/**
	 * The id of the worker associated with this split
	 */
	
	private final int id_worker;
	
	/**
	 * The starting id of the node that is the root of the route
	 */
	
	private final int start_location;
	
	/**
	 * The id of the first on-demand task.
	 */
	private final int min_id_ondemand;
	
	/**
	 * This method creates a new instance of the HpMP split algorithm
	 * @param distances
	 * @param m
	 * @param M
	 */
	public InsertorConditionalIdle(DistanceMatrix driving_distances, DistanceMatrix d_times, DistanceMatrix w_times,double time_limit,double walkd_limit,ArrayList<Double> serv_times, ArrayList<Integer> ids, int worker_id, int start, int cutoff) {
		this.driving_distances = driving_distances;
		this.driving_times = d_times;
		this.walking_times = w_times;
		this.route_duration_limit = time_limit;
		this.route_walkdist_limit = walkd_limit;
		this.service_times = serv_times;
		this.not_accepted_ids = ids;
		this.id_worker = worker_id;
		this.start_location = start;
		this.min_id_ondemand = cutoff;
	}
	
	@Override
	public Solution insert(Route r){	
		
		// Initialize the solution
		
		VRPSolution s = new VRPSolution();
		int unserved_request = not_accepted_ids.get(not_accepted_ids.size()-1);
		double of = 0.0;
		
		// We will create a route that only has the new request:
			
			// Initialize the route and add the depot:
			
				Route r_new=JVRAEnv.getRouteFactory().buildRoute();
				r_new.add(0);
				
			// Initialize the reward and the service time:
				
				int reward = 0;
				double service_time = 0;
				
			// Adds the new request:
				
				reward++;
				r_new.add(unserved_request);
				service_time += service_times.get(unserved_request);
				
			// Compute the cost of the route:
				
				double cost = (driving_times.getDistance(0, 1) + driving_times.getDistance(1, 0))*GlobalParameters.VARIABLE_COST;
				if(driving_times.getDistance(0, 1) + driving_times.getDistance(1, 0) + service_times.get(unserved_request) +GlobalParameters.PARKING_TIME_MIN > route_duration_limit) {
					cost = 100000;
					reward = -1000;
				}
				
			// Sets the main attributes of this route:
				
				String route_chain = "";
				route_chain+="("+0+"-"+unserved_request+");("+unserved_request+"-"+0+")";
				r_new.add(0);
				r_new.setAttribute(RouteAttribute.SERVICE_TIME, service_time);
				r_new.setAttribute(RouteAttribute.COST,cost );
				r_new.setAttribute(RouteAttribute.DURATION, driving_times.getDistance(0, 1) + driving_times.getDistance(1, 0) + service_times.get(unserved_request)+GlobalParameters.PARKING_TIME_MIN+GlobalParameters.ROUTE_DURATION_LIMIT-route_duration_limit);
				r_new.setAttribute(RouteAttribute.CHAIN, "NotApplicable");
				r_new.setAttribute(RouteAttribute.CHAIN_FORMAT, route_chain);
				r_new.setAttribute(RouteAttribute.WORKER_ID, id_worker);
				r_new.setAttribute(RouteAttribute.START_NODE,start_location);
				r_new.setAttribute(RouteAttribute.REWARD, reward);
				r_new.setAttribute(RouteAttribute.START_TIME, GlobalParameters.ROUTE_DURATION_LIMIT-route_duration_limit);
				r_new.setAttribute(RouteAttribute.START_WALK_DISTANCE, GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT-route_walkdist_limit);
				r_new.setAttribute(RouteAttribute.IS_BACK_TRIP,false);
				r_new.setAttribute(RouteAttribute.CREATED_BY,"InsertorIdle");
				r_new.setAttribute(RouteAttribute.DISTANCE, GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT-route_walkdist_limit);
				r_new.setAttribute(RouteAttribute.POTENTIAL, 0.0);
				
			// Adds the route to the solution:
				
				s.addRoute(r_new);
				
			// Update the objective function:
				
				of+=(driving_times.getDistance(0, 1) + driving_times.getDistance(1, 0))*GlobalParameters.VARIABLE_COST;
				s.setOF(of);
				
		// Return the solution:
				
		return s;
		
	}

	public int getMin_id_ondemand() {
		return min_id_ondemand;
	}

	public DistanceMatrix getDriving_distances() {
		return driving_distances;
	}

	public DistanceMatrix getWalking_times() {
		return walking_times;
	}
	

}
