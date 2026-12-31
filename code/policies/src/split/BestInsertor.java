package split;

import java.util.ArrayList;
import java.util.List;

import core.DistanceMatrix;
import core.Insertor;
import core.JVRAEnv;
import core.Route;
import core.RouteAttribute;
import core.Solution;
import core.VRPSolution;
import parameters.GlobalParameters;

/**
 * Best insertion of a new request in the route of a worker that is out of the depot (Section 4.4.1 of the paper).
 * 
 * It returns up to two routes: one with the best new parking stop, and one with the best insertion on foot.
 * On foot, the request joins the walk of a parking stop, or starts one if that stop has none.
 * Each insertion is the feasible one with the smallest increase in the duration of the route.
 * 
 * The rows of the matrices are the positions in the route, followed by the new request.
 */
public class BestInsertor implements Insertor{

	/**
	 * Values of CREATED_BY. {@link core.SequenceRouteHashCode} uses them, because routes with the same requests
	 * in the same order can use the vehicle in different ways.
	 */
	public static final String CREATED_BY_WALK = "BestInsertorWalk";
	
	public static final String CREATED_BY_DRIVE = "BestInsertorDrive";
	
	private final DistanceMatrix driving_distances;
	private final DistanceMatrix driving_times;
	private final DistanceMatrix walking_distances;
	private final DistanceMatrix walking_times;
	
	/**
	 * Time at which the worker can leave the current location
	 */
	private final double start_time;
	
	/**
	 * Distance walked when leaving the current location
	 */
	private final double start_walk_distance;
	
	private final ArrayList<Double> service_times;
	private final int new_request;
	private final int id_worker;
	private final int start_location;
	private final int min_id_ondemand;
	
	/**
	 * Has the worker already walked from the current location? There is at most one walk per parking stop.
	 */
	private final boolean start_walk_done;
	
	public BestInsertor(DistanceMatrix driving_distances, DistanceMatrix driving_times, DistanceMatrix walking_distances, DistanceMatrix walking_times, double start_time, double start_walk_distance, ArrayList<Double> service_times, int new_request, int id_worker, int start_location, int min_id_ondemand, boolean start_walk_done) {
		this.driving_distances = driving_distances;
		this.driving_times = driving_times;
		this.walking_distances = walking_distances;
		this.walking_times = walking_times;
		this.start_time = start_time;
		this.start_walk_distance = start_walk_distance;
		this.service_times = service_times;
		this.new_request = new_request;
		this.id_worker = id_worker;
		this.start_location = start_location;
		this.min_id_ondemand = min_id_ondemand;
		this.start_walk_done = start_walk_done;
	}
	
	/**
	 * @param visited the stops visited by a worker, up to the current location
	 * @param status the parking spot at each of them, or -1 if the worker is with the vehicle
	 * @return true if the worker is at this location because of the return of a walk
	 */
	public static boolean hasWalkedFrom(int location, List<Integer> visited, List<Integer> status) {
		int last = visited.size()-1;
		return last > 0 && visited.get(last) == location && status.get(last-1) != -1;
	}
	
	@SuppressWarnings("unchecked")
	@Override
	public Solution insert(Route r) {
		
		ArrayList<Integer> stops = (ArrayList<Integer>) r.getAttribute(RouteAttribute.STOPS);
		ArrayList<Integer> parking = (ArrayList<Integer>) r.getAttribute(RouteAttribute.PARKING_SPOTS);
		ArrayList<Double> times = (ArrayList<Double>) r.getAttribute(RouteAttribute.ARRIVAL_TIMES);
		
		VRPSolution s = new VRPSolution();
		s.setOF(0);
		
		int current = findCurrentPosition(times);
		if(current == -1) {
			return s;
		}
		
		Route drive = insertDriving(r, stops, parking, current);
		if(drive != null) {
			s.addRoute(drive);
			s.setOF(s.getOF() + (double) drive.getAttribute(RouteAttribute.COST));
		}
		
		Route walk = insertWalking(r, stops, parking, times, current);
		if(walk != null) {
			s.addRoute(walk);
			s.setOF(s.getOF() + (double) walk.getAttribute(RouteAttribute.COST));
		}
		
		return s;
	}
	
	/**
	 * @return the position of the current location, or -1 if the route has ended
	 */
	private int findCurrentPosition(ArrayList<Double> times) {
		for(int position = 1; position < times.size(); position++) {
			if(times.get(position) > start_time + GlobalParameters.DECIMAL_PRECISION) {
				return position-1;
			}
		}
		return -1;
	}
	
	private Route insertDriving(Route r, ArrayList<Integer> stops, ArrayList<Integer> parking, int current) {
		
		int new_row = driving_times.size()-1;
		double duration = (double) r.getAttribute(RouteAttribute.DURATION);
		double best_time = Double.POSITIVE_INFINITY;
		int best_position = -1;
		
		for(int position = current+1; position < stops.size(); position++) {
			if(parking.get(position-1) == -1 && parking.get(position) == -1) {
				double time = detour(driving_times, position-1, new_row, position) + service_times.get(new_request) + GlobalParameters.PARKING_TIME_MIN;
				if(time < best_time && duration + time <= GlobalParameters.ROUTE_DURATION_LIMIT) {
					best_time = time;
					best_position = position;
				}
			}
		}
		
		if(best_position == -1) {
			return null;
		}
		
		ArrayList<Integer> new_stops = new ArrayList<Integer>(stops);
		ArrayList<Integer> new_parking = new ArrayList<Integer>(parking);
		new_stops.add(best_position, new_request);
		new_parking.add(best_position, -1);
		
		Route r_new = buildRoute(r, new_stops, new_parking, current, best_position, best_time);
		double cost = detour(driving_distances, best_position-1, new_row, best_position)*GlobalParameters.VARIABLE_COST;
		r_new.setAttribute(RouteAttribute.COST, (double) r.getAttribute(RouteAttribute.COST) + cost);
		r_new.setAttribute(RouteAttribute.CREATED_BY, CREATED_BY_DRIVE);
		return r_new;
	}
	
	private Route insertWalking(Route r, ArrayList<Integer> stops, ArrayList<Integer> parking, ArrayList<Double> times, int current) {
		
		int new_row = walking_times.size()-1;
		double duration = (double) r.getAttribute(RouteAttribute.DURATION);
		double walk_distance = (double) r.getAttribute(RouteAttribute.DISTANCE);
		double best_time = Double.POSITIVE_INFINITY;
		double best_distance = Double.POSITIVE_INFINITY;
		int best_position = -1;
		int best_spot = -1;
		boolean best_is_new_walk = false;
		
		for(int spot = current; spot < stops.size()-1; spot++) {
			
			boolean is_parking_stop = parking.get(spot) == -1 && stops.get(spot) != 0;
			boolean is_end_of_walk = spot == current ? start_walk_done : parking.get(spot-1) != -1;
			if(!is_parking_stop || is_end_of_walk) {
				continue;
			}
			
			// Find the cheapest position in the walk of this parking stop:
			
			boolean is_new_walk = parking.get(spot+1) == -1;
			double walk_time = 0;
			double time = Double.POSITIVE_INFINITY;
			double distance = Double.POSITIVE_INFINITY;
			int position = -1;
			
			if(is_new_walk) {
				time = detour(walking_times, spot, new_row, spot);
				distance = detour(walking_distances, spot, new_row, spot);
				position = spot+1;
			}else {
				int end = spot;
				do {
					end++;
					double detour_time = detour(walking_times, end-1, new_row, end);
					if(detour_time < time) {
						time = detour_time;
						distance = detour(walking_distances, end-1, new_row, end);
						position = end;
					}
				} while(parking.get(end) != -1);
				walk_time = times.get(end) - times.get(spot);
			}
			time += service_times.get(new_request);
			
			// Check the limits:
			
			if(time < best_time 
					&& walk_time + time <= GlobalParameters.SUBTOUR_TIME_LIMIT 
					&& duration + time <= GlobalParameters.ROUTE_DURATION_LIMIT 
					&& walk_distance + distance <= GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT) {
				best_time = time;
				best_distance = distance;
				best_position = position;
				best_spot = spot;
				best_is_new_walk = is_new_walk;
			}
		}
		
		if(best_position == -1) {
			return null;
		}
		
		ArrayList<Integer> new_stops = new ArrayList<Integer>(stops);
		ArrayList<Integer> new_parking = new ArrayList<Integer>(parking);
		new_stops.add(best_position, new_request);
		new_parking.add(best_position, stops.get(best_spot));
		if(best_is_new_walk) {
			new_stops.add(best_position+1, stops.get(best_spot));
			new_parking.add(best_position+1, -1);
		}
		
		Route r_new = buildRoute(r, new_stops, new_parking, current, best_position, best_time);
		r_new.setAttribute(RouteAttribute.COST, r.getAttribute(RouteAttribute.COST));
		r_new.setAttribute(RouteAttribute.DISTANCE, walk_distance + best_distance);
		r_new.setAttribute(RouteAttribute.CREATED_BY, CREATED_BY_WALK);
		return r_new;
	}
	
	/**
	 * @return the increase when visiting the new request between two positions
	 */
	private static double detour(DistanceMatrix matrix, int from, int new_row, int to) {
		double direct = from == to ? 0 : matrix.getDistance(from, to);
		return matrix.getDistance(from, new_row) + matrix.getDistance(new_row, to) - direct;
	}
	
	/**
	 * @return the position of the new request in the list of requests of the route: right after the request visited before it
	 */
	private static int findOrder(Route r, ArrayList<Integer> stops, ArrayList<Integer> parking, int new_position) {
		int previous = new_position-1;
		while(previous > 0 && parking.get(previous) == -1 && parking.get(previous-1) != -1) { //The return to the vehicle is not a visit
			previous--;
		}
		return Math.max(r.positionOf(stops.get(previous)), 0) + 1; //The list may not have the start location
	}
	
	/**
	 * Builds the route that starts at the current location, with all its attributes except how it was created and its cost
	 */
	private Route buildRoute(Route r, ArrayList<Integer> stops, ArrayList<Integer> parking, int current, int new_position, double added_time) {
		
		Route r_new = JVRAEnv.getRouteFactory().buildRoute();
		int reward = 1;
		r_new.add(0);
		for(int i = 1; i < r.size()-1; i++) {
			int node = r.get(i);
			if(node >= min_id_ondemand && node != start_location) {
				reward++;
			}
			r_new.add(node);
		}
		if(start_location > min_id_ondemand) {
			reward++;
		}
		r_new.add(0);
		r_new.insert(new_request, findOrder(r, stops, parking, new_position));
		
		// The first arc has tail 0: computeRouteMetricsAtEachStepNew replaces it with the start node
		
		StringBuilder chain = new StringBuilder();
		for(int i = current; i < stops.size()-1; i++) {
			int tail = i == current ? 0 : stops.get(i);
			String type = parking.get(i) == -1 && parking.get(i+1) == -1 ? "-" : "_";
			chain.append("("+tail+type+stops.get(i+1)+");");
		}
		
		r_new.setAttribute(RouteAttribute.SERVICE_TIME, (double) r.getAttribute(RouteAttribute.SERVICE_TIME) + service_times.get(new_request));
		r_new.setAttribute(RouteAttribute.DURATION, (double) r.getAttribute(RouteAttribute.DURATION) + added_time);
		r_new.setAttribute(RouteAttribute.DISTANCE, r.getAttribute(RouteAttribute.DISTANCE));
		r_new.setAttribute(RouteAttribute.CHAIN, "NotApplicable");
		r_new.setAttribute(RouteAttribute.CHAIN_FORMAT, chain.toString());
		r_new.setAttribute(RouteAttribute.WORKER_ID, id_worker);
		r_new.setAttribute(RouteAttribute.START_NODE, start_location);
		r_new.setAttribute(RouteAttribute.START_TIME, start_time);
		r_new.setAttribute(RouteAttribute.START_WALK_DISTANCE, start_walk_distance);
		r_new.setAttribute(RouteAttribute.REWARD, reward);
		r_new.setAttribute(RouteAttribute.IS_BACK_TRIP, false);
		r_new.setAttribute(RouteAttribute.POTENTIAL, 0.0);
		return r_new;
	}

}
