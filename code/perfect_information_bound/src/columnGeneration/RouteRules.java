package columnGeneration;

import java.util.HashSet;

import dataStructures.Arc;
import dataStructures.GraphManager;
import dataStructures.Node;
import parameters.GlobalParameters;

/**
 * The rules that a route must follow in the bound, calculated directly from the route.
 * The pricing applies the same rules while it builds the routes.
 */
public final class RouteRules {

	private RouteRules() {
	}

	/**
	 * Checks a route written as in the columns: "(9-1);(1_2);(2_1);(1-9)", with "-" for driving and "_" for walking. 
	 * The depot can be written as the start or the end depot.
	 * @return the first rule that the route breaks, or null if it is allowed
	 */
	public static String brokenRule(String route) {
		int end = GraphManager.end_depot.id;
		double time = 0;          // The worker leaves the depot at time 0
		double walked = 0;        // Walking distance of the route
		double walk_time = 0;     // Duration of the current walk
		int parked_at = -1;       // Parking stop of the current walk, -1 if the worker is not on a walk
		HashSet<Integer> visited = new HashSet<Integer>();
		
		for(String step : route.replaceAll("[() ]", "").split(";")) {
			boolean drive = step.contains("-");
			String[] ends = step.split(drive ? "-" : "_");
			int tail = Integer.parseInt(ends[0]) == end ? 0 : Integer.parseInt(ends[0]);
			int head = Integer.parseInt(ends[1]) == 0 ? end : Integer.parseInt(ends[1]);
			Arc arc = GraphManager.arcs.get(tail+(drive ? "-" : "_")+head);
			if(arc == null) {
				return "arc not allowed";
			}
			time += arc.getTime();
			
			if(drive) {
				if(parked_at != -1) {
					return "drives before returning to the car";
				}
			}else {
				if(parked_at == -1) {
					parked_at = tail;
					walk_time = 0;
				}
				walked += arc.getDistance();
				walk_time += arc.getTime();
			}
			
			if(!drive && head == parked_at) {
				parked_at = -1;
			}else if(head != end) {
				Node customer = arc.getHead();
				if(!visited.add(head)) {
					return "request served twice";
				}
				double wait = Math.max(0, customer.tw_a - time);
				time += wait + customer.service;
				if(!drive) {
					walk_time += customer.service;
				}
			}
			if(walk_time > GlobalParameters.SUBTOUR_TIME_LIMIT) {
				return "walk over the time limit";
			}
			if(walked > GlobalParameters.ROUTE_WALKING_DISTANCE_LIMIT) {
				return "walking distance over the limit";
			}
			if(time > GlobalParameters.ROUTE_DURATION_LIMIT) {
				return "route over the time limit";
			}
		}
		return null;
	}
}
