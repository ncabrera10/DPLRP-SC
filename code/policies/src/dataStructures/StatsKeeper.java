package dataStructures;

import java.util.ArrayList;

/**
 * This class hold the key statistics of the current run. 
 * 
 * 
 * @author nicolas.cabrera-malik
 *
 */
public class StatsKeeper {

	/**
	 * Array that stores the times that it took to solve a given reopt subproblem
	 */
	public ArrayList<Double> subproblem_cputimes;
	
	/**
	 * Stores the maximum time for solving the reopt subproblem
	 */
	public double longest_time = 0;
	
	/**
	 * Stores the minimum time for solving the reopt subproblem
	 */
	public double shortest_time = Double.POSITIVE_INFINITY;
	
	/**
	 * Stores the total time for solving the reopt subproblem
	 */
	public double total_time = 0;
	
	/**
	 * This method creates a new container for the key performance metrics
	 */
	public StatsKeeper() {
		
		subproblem_cputimes = new ArrayList<Double>();
		
	}
	
	/**
	 * This methods adds a new time to the pool
	 * @param new_time
	 */
	public void addTime(double new_time) {
		
		if(new_time < shortest_time) {
			shortest_time = new_time;
		}
		if(longest_time < new_time) {
			longest_time = new_time;
		}
		total_time+=new_time;
		subproblem_cputimes.add(new_time);
		
	}
	
	
	
}
