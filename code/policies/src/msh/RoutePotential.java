package msh;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

import core.Route;
import core.RouteAttribute;
import dataStructures.Arc;
import dataStructures.CustomerNode;
import parameters.GlobalParameters;

/**
 * Number of future requests that fit in a route, using only the part of the route that is still ahead.
 * 
 * A request can be inserted between two stops connected by the vehicle, or in a new trip from the depot after the route.
 * If the arrival times are respected, the vehicle must leave after the request arrives, and a new trip must end within the day.
 */
public class RoutePotential {
	
	/**
	 * Time at which the worker is back at the depot, or the current time if the worker is already there
	 */
	private final double end_time;
	
	/**
	 * Driving arcs that are still ahead: tail and head
	 */
	private final ArrayList<int[]> trips = new ArrayList<int[]>();
	
	/**
	 * Departure time of each of these arcs
	 */
	private final ArrayList<Double> departures = new ArrayList<Double>();
	
	/**
	 * @param r a route with its stops, arrival times and parking spots
	 * @param current_time
	 */
	@SuppressWarnings("unchecked")
	public RoutePotential(Route r, double current_time) {
		
		ArrayList<Integer> stops = (ArrayList<Integer>) r.getAttribute(RouteAttribute.STOPS);
		ArrayList<Double> times = (ArrayList<Double>) r.getAttribute(RouteAttribute.ARRIVAL_TIMES);
		ArrayList<Integer> parking = (ArrayList<Integer>) r.getAttribute(RouteAttribute.PARKING_SPOTS);
		
		// The routes of the current plan started before: their worker is only available from the actual time.
		
		Object actual_time = r.getAttribute(RouteAttribute.ACTUAL_TIME);
		double available_from = actual_time == null ? times.get(0) : (double) actual_time;
		
		for(int i = 0; i < stops.size()-1; i++) {
			boolean is_ahead = times.get(i) >= available_from - GlobalParameters.DECIMAL_PRECISION;
			boolean is_driving = parking.get(i) == -1 && parking.get(i+1) == -1;
			if(is_ahead && is_driving) {
				trips.add(new int[]{stops.get(i), stops.get(i+1)});
				departures.add(times.get(i));
			}
		}
		end_time = Math.max(times.get(times.size()-1), current_time);
	}
	
	/**
	 * @param requests the future requests of a scenario
	 * @param arcs the arcs of that scenario
	 * @param respect_arrivals
	 * @return how many of them fit in the time left, starting with the ones that add the least time
	 */
	public int countInsertions(List<CustomerNode> requests, Map<String,Arc> arcs, boolean respect_arrivals) {
		
		double[] costs = new double[requests.size()];
		for(int k = 0; k < costs.length; k++) {
			costs[k] = computeCheapestInsertion(requests.get(k), arcs, respect_arrivals);
		}
		return countCheapest(costs, costs.length, getTimeLeft());
	}
	
	/**
	 * @param costs their order changes
	 * @param number_costs only the first ones are used
	 * @param time_left
	 * @return how many fit in the time left, starting with the cheapest
	 */
	static int countCheapest(double[] costs, int number_costs, double time_left) {
		// Usually few fit, so taking the cheapest one each time is faster than sorting
		int inserted = 0;
		while(inserted < number_costs) {
			int cheapest = inserted;
			for(int k = inserted+1; k < number_costs; k++) {
				if(costs[k] < costs[cheapest]) {
					cheapest = k;
				}
			}
			double cost = costs[cheapest];
			if(time_left <= cost) {
				break;
			}
			costs[cheapest] = costs[inserted];
			time_left -= cost;
			inserted++;
		}
		return inserted;
	}
	
	double getTimeLeft() {
		return GlobalParameters.ROUTE_DURATION_LIMIT - end_time;
	}
	
	int getNumberTrips() {
		return trips.size();
	}
	
	/** @return tail and head */
	int[] getTrip(int i) {
		return trips.get(i);
	}
	
	double getDeparture(int i) {
		return departures.get(i);
	}
	
	private double computeCheapestInsertion(CustomerNode request, Map<String,Arc> arcs, boolean respect_arrivals) {
		
		double arrival = respect_arrivals ? request.tw_a : 0;
		double best = Double.POSITIVE_INFINITY;
		for(int i = 0; i < trips.size(); i++) {
			int[] trip = trips.get(i);
			Arc arc_removed = arcs.get(trip[0]+"-"+trip[1]);
			if(arc_removed != null && departures.get(i) >= arrival) {
				best = Math.min(best, computeTimeVia(trip[0], request, trip[1], arcs) - arc_removed.getTime());
			}
		}
		
		double new_trip = computeTimeVia(0, request, 0, arcs);
		return arrival + new_trip <= GlobalParameters.ROUTE_DURATION_LIMIT ? Math.min(best, new_trip) : best;
	}
	
	private static double computeTimeVia(int from, CustomerNode request, int to, Map<String,Arc> arcs) {
		Arc arc_in = arcs.get(from+"-"+request.id);
		Arc arc_out = arcs.get(request.id+"-"+to);
		return arc_in == null || arc_out == null ? Double.POSITIVE_INFINITY : arc_in.getTime() + request.service + arc_out.getTime();
	}
	
}
