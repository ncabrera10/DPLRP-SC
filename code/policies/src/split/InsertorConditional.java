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
 * on an existing route. It only considers the workers which are currently out from the depot.
 * 
 */
public class InsertorConditional implements Insertor{

	/**
	 * The distance matrix
	 */
	private final DistanceMatrix driving_distances;
	
	/**
	 * The driving times matrix
	 */
	private final DistanceMatrix driving_times;
	
	/**
	 * The walking distances matrix
	 */
	private final DistanceMatrix walking_distances;
	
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
	public InsertorConditional(DistanceMatrix driving_distances, DistanceMatrix d_times,DistanceMatrix walking_distances, DistanceMatrix w_times,double time_limit,double walkd_limit,ArrayList<Double> serv_times, ArrayList<Integer> ids, int worker_id, int start, int cutoff) {
		this.driving_distances = driving_distances;
		this.driving_times = d_times;
		this.walking_times = w_times;
		this.walking_distances = walking_distances;
		this.route_duration_limit = time_limit;
		this.route_walkdist_limit = walkd_limit;
		this.service_times = serv_times;
		this.not_accepted_ids = ids;
		this.id_worker = worker_id;
		this.start_location = start;
		this.min_id_ondemand = cutoff;
	}
	
	@SuppressWarnings("unchecked")
	@Override
	public Solution insert(Route r){	
		
	
		// Initialize the solution
		
		VRPSolution s = new VRPSolution();
		
		try {
			
		
			// Logic to evaluate the insertion of the new task into the route: each position..
			
				// Recover the stops and the parking status at each stop:
			
					ArrayList<Integer> stops = (ArrayList<Integer>) r.getAttribute(RouteAttribute.STOPS);
					ArrayList<Integer> park_status = (ArrayList<Integer>) r.getAttribute(RouteAttribute.PARKING_SPOTS);
					ArrayList<Double> arrival_times = (ArrayList<Double>) r.getAttribute(RouteAttribute.ARRIVAL_TIMES);
					
				// Recover the current attributes of the route:
					
					double current_duration = (double) r.getAttribute(RouteAttribute.DURATION);
					double current_walkDist = (double) r.getAttribute(RouteAttribute.DISTANCE);
					double current_cost = (double) r.getAttribute(RouteAttribute.COST);
					double current_serviceTime = (double) r.getAttribute(RouteAttribute.SERVICE_TIME);
					
				// Iterate over each not yet accepted request:
					
					int unserved_request = not_accepted_ids.get(not_accepted_ids.size()-1);
					int pos_new = driving_distances.size()-1;
					double current_time = GlobalParameters.ROUTE_DURATION_LIMIT - route_duration_limit;
					double of = 0;
					double best_cost = Double.POSITIVE_INFINITY;
					int min_pos = -1;
					
				// Compute the position in which we can actually insert the task:
					
					for(int position = 1; position < stops.size() && min_pos == -1; position++) {
						if(arrival_times.get(position) > current_time+Math.pow(10,-GlobalParameters.PRECISION)) {
							min_pos = position;
						}
					}
					
					// Iterate over each possible position in which the request can be inserted:
						
						for(int position = 1; position < stops.size(); position++) {
							
							// Evaluate if the insertion would be driving/walking:
							
								if(park_status.get(position-1) == -1 && park_status.get(position) == -1) { //driving
									
									// We can only insert the new task after the current time:
									
										if(arrival_times.get(position) > current_time+Math.pow(10,-GlobalParameters.PRECISION)) {
											
											
											// Compute the metrics:
											
												// Increase in time:
											
													double inc_time = driving_times.getDistance(position-1, pos_new) + driving_times.getDistance(pos_new, position) - driving_times.getDistance(position-1, position);
													inc_time += service_times.get(unserved_request) + GlobalParameters.PARKING_TIME_MIN;
													
												// Increase in driving distance:
										
													double inc_dis = driving_distances.getDistance(position-1, pos_new) + driving_distances.getDistance(pos_new, position) - driving_distances.getDistance(position-1, position);
											
											// Evaluate the cost of an insertion (Just driving) and its feasibility:
												
												if(inc_dis*GlobalParameters.VARIABLE_COST + current_cost < best_cost && current_duration + inc_time <= GlobalParameters.ROUTE_DURATION_LIMIT) {
													
													// Update the best cost:
													
														best_cost = inc_dis*GlobalParameters.VARIABLE_COST + current_cost;
													
													// Create the new route:
													
														Route r_new=JVRAEnv.getRouteFactory().buildRoute();
														r_new.add(0);
														int reward = 0;
														double service_time = 0;
														for(int i = 1; i < r.size()-1; i++) {
															int node = r.get(i);
															if(node >= this.min_id_ondemand && node != this.start_location) {
																reward++;
															}
															r_new.add(node);
															
														}
														reward++;
														r_new.add(unserved_request);
														service_time += service_times.get(unserved_request);
														
														if(this.start_location > this.min_id_ondemand) {
															reward++;
														}
														
														
														String route_chain = "";
														ArrayList<Integer> stops_aux = new ArrayList<Integer>();
														ArrayList<Integer> parkstatus_aux = new ArrayList<Integer>();
														
														int num_stops = 0;
														for(int i = 0; i < stops.size(); i++) {
															if(arrival_times.get(i) > current_time+Math.pow(10,-GlobalParameters.PRECISION)) {
																stops_aux.add(stops.get(i));
																parkstatus_aux.add(park_status.get(i));
																num_stops++;
															}
														}
														
														
														stops_aux.add(position-(stops.size()-num_stops), unserved_request);
														parkstatus_aux.add(position-(stops.size()-num_stops), -1);
														
														if(parkstatus_aux.get(0) != -1) {
															route_chain+="("+0+"_"+stops_aux.get(0)+");";
														}else {
															route_chain+="("+0+"-"+stops_aux.get(0)+");";
														}
														
														for(int i=0;i<stops_aux.size()-1;i++) {
															if(parkstatus_aux.get(i)==-1 && parkstatus_aux.get(i+1) == -1) {
																route_chain+="("+stops_aux.get(i)+"-"+stops_aux.get(i+1)+");";
															}
															else {
																route_chain+="("+stops_aux.get(i)+"_"+stops_aux.get(i+1)+");";
															}
														}
														
													
														r_new.add(0);
														r_new.setAttribute(RouteAttribute.SERVICE_TIME, service_time + current_serviceTime);
														r_new.setAttribute(RouteAttribute.COST, inc_dis*GlobalParameters.VARIABLE_COST + current_cost);
														r_new.setAttribute(RouteAttribute.DURATION, current_duration + inc_time);
														r_new.setAttribute(RouteAttribute.CHAIN, "NotApplicable");
														r_new.setAttribute(RouteAttribute.CHAIN_FORMAT, route_chain);
														r_new.setAttribute(RouteAttribute.WORKER_ID, id_worker);
														r_new.setAttribute(RouteAttribute.START_NODE,start_location);
														r_new.setAttribute(RouteAttribute.REWARD, reward);
														r_new.setAttribute(RouteAttribute.START_TIME, GlobalParameters.ROUTE_DURATION_LIMIT-route_duration_limit);
														r_new.setAttribute(RouteAttribute.START_WALK_DISTANCE, GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT-route_walkdist_limit);
														r_new.setAttribute(RouteAttribute.IS_BACK_TRIP,false);
														r_new.setAttribute(RouteAttribute.CREATED_BY,"InsertorConditionalDriv");
														r_new.setAttribute(RouteAttribute.DISTANCE, current_walkDist);
														r_new.setAttribute(RouteAttribute.POTENTIAL, 0.0);
														
														
														if(s.size() >= 1) { //We keep only the best insertion
															s.remove(0);
														}
														
														s.addRoute(r_new);
														of+=inc_dis*GlobalParameters.VARIABLE_COST + current_cost;

												}
												
											// Evaluate the possibility of inserting the node as a walking subtour starting at the node in position-1
												
												// Compute the metrics:
												
													// Increase in time:
												
														double inc_time_subt = walking_times.getDistance(position-1, pos_new) + walking_times.getDistance(pos_new, position-1);
														inc_time_subt += service_times.get(unserved_request);
													
													// Increase in walking distance:
														
														double inc_walk_dis_subt = walking_distances.getDistance(position-1, pos_new) + walking_distances.getDistance(pos_new, position-1);
														
												
												if(position > min_pos+1 && current_duration + inc_time_subt <= GlobalParameters.ROUTE_DURATION_LIMIT && inc_walk_dis_subt +  current_walkDist <= GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT) {
													
													
													// Create the new route:
													
														Route r_new=JVRAEnv.getRouteFactory().buildRoute();
														r_new.add(0);
														int reward = 0;
														double service_time = 0;
														for(int i = 1; i < r.size()-1; i++) {
															int node = r.get(i);
															if(node >= this.min_id_ondemand && node != this.start_location) {
																reward++;
															}
															r_new.add(node);
															
														}
														reward++;
														r_new.add(unserved_request);
														service_time += service_times.get(unserved_request);
														
														if(this.start_location > this.min_id_ondemand) {
															reward++;
														}
														
														
														String route_chain = "";
														ArrayList<Integer> stops_aux = new ArrayList<Integer>();
														ArrayList<Integer> parkstatus_aux = new ArrayList<Integer>();
														
														int num_stops = 0;
														for(int i = 0; i < stops.size(); i++) {
															if(arrival_times.get(i) > current_time+Math.pow(10,-GlobalParameters.PRECISION)) {
																stops_aux.add(stops.get(i));
																parkstatus_aux.add(park_status.get(i));
																num_stops++;
															}
														}
														
														stops_aux.add(position-(stops.size()-num_stops), unserved_request);
														stops_aux.add(position-(stops.size()-num_stops)+1, stops_aux.get(position-(stops.size()-num_stops)-1));
														parkstatus_aux.add(position-(stops.size()-num_stops), stops_aux.get(position-(stops.size()-num_stops)-1));
														parkstatus_aux.add(position-(stops.size()-num_stops)+1, -1);
														
														/**
														
														System.out.println(stops_aux.toString());
														*/
														
														if(parkstatus_aux.get(0) != -1) {
															route_chain+="("+0+"_"+stops_aux.get(0)+");";
														}else {
															route_chain+="("+0+"-"+stops_aux.get(0)+");";
														}
														
														for(int i=0;i<stops_aux.size()-1;i++) {
															if(parkstatus_aux.get(i)==-1 && parkstatus_aux.get(i+1) == -1) {
																route_chain+="("+stops_aux.get(i)+"-"+stops_aux.get(i+1)+");";
															}
															else {
																route_chain+="("+stops_aux.get(i)+"_"+stops_aux.get(i+1)+");";
															}
														}
														
														r_new.add(0);
														r_new.setAttribute(RouteAttribute.SERVICE_TIME, service_time + current_serviceTime);
														r_new.setAttribute(RouteAttribute.COST, current_cost);
														r_new.setAttribute(RouteAttribute.DURATION, current_duration + inc_time_subt);
														r_new.setAttribute(RouteAttribute.CHAIN, "NotApplicable");
														r_new.setAttribute(RouteAttribute.CHAIN_FORMAT, route_chain);
														r_new.setAttribute(RouteAttribute.WORKER_ID, id_worker);
														r_new.setAttribute(RouteAttribute.START_NODE,start_location);
														r_new.setAttribute(RouteAttribute.REWARD, reward);
														r_new.setAttribute(RouteAttribute.START_TIME, GlobalParameters.ROUTE_DURATION_LIMIT-route_duration_limit);
														r_new.setAttribute(RouteAttribute.START_WALK_DISTANCE, GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT-route_walkdist_limit);
														r_new.setAttribute(RouteAttribute.IS_BACK_TRIP,false);
														r_new.setAttribute(RouteAttribute.CREATED_BY,"InsertorConditionalWalk");
														r_new.setAttribute(RouteAttribute.DISTANCE, current_walkDist + inc_walk_dis_subt);
														r_new.setAttribute(RouteAttribute.POTENTIAL, 0.0);
														
														
														if(s.size() >= 1) { //We keep only the best insertion
															s.remove(0);
														}
														
														s.addRoute(r_new);
														of+=current_cost;
					
												}
												
											
										}
									
										
										
								}
	
						}		
					
			// Set the objective function:
						
				s.setOF(of);
			
		}catch(Exception e) {
			System.out.println("Error trying to insert the new customer in a route - InsertorConditional");
			e.printStackTrace();
			System.exit(0);
		}
		
		// Return the new routes:
		
		return s;
		
	}
	

}
