package split;

import java.util.List;

import core.TSPSolution;
import parameters.GlobalParameters;

/**
 * Checks the maximum duration of a walk in the split. 
 * A walk lasts from the moment the worker leaves the vehicle until the worker is back: 
 * walking plus the services made on foot, without the service at the parking stop.
 */
final class SubtourLimit {

	private SubtourLimit() {
	}

	/**
	 * Checks an arc of the split, from state (l,m) to state (p,j): the worker leaves the parking stop in position l-1, 
	 * parks in position p-1 and serves the tour from position m until a position before j.
	 * @param walking_time total walking time of the arc
	 * @param service_time total service time of the arc
	 */
	static boolean isRespected(TSPSolution tour, List<Double> service_times, int l, int m, int p, double walking_time, double service_time) {
		double not_on_foot = 0;
		if(p > m) {
			not_on_foot = service_times.get(tour.get(p-1));
		}
		return walking_time + service_time - not_on_foot <= GlobalParameters.SUBTOUR_TIME_LIMIT;
	}
}
