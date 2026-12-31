package columnGeneration;

import java.util.ArrayList;
import java.util.Arrays;

import org.jorlib.frameworks.columnGeneration.colgenMain.AbstractColumn;

import pricingProblem.PricingProblem;

/**
 * Implementation of a column in the CG.
 * A column is a route visiting some customers respecting the time windows, the skills requirements, the walking distance, and the vehicle capacity.
 * 
 */

public final class RoutePattern extends AbstractColumn<CG,PricingProblem>{

	/** Abstract Column - This class defines a column in the CG process. **/
	/** Defines a column. Each column has information regarding if a client is visited or not **/
	/** This information is stores in yield vector **/
	
	/**
	 * Vector that states if a customer is visited or not in the route
	 */
	public final int[] yieldVector;
	
	/**
	 * Total cost of this route: variable cost associated with driving
	 */
	public double cost;
	
	/**
	 * Total number of OnDemand requests served associated to this route
	 */
	public double reward;
	
	/**
	 * Total time associated to this route
	 */
	public double time;
	
	/**
	 * Total walking distance associated to this route
	 */
	public double walking_distance;
	
	/**
	 * Number of walking loops
	 */
	public int walking_loops;
	
	/**
	 * Reduced cost (when the path was created)
	 */
	public double reduced_cost;
	
	/**
	 * Total waiting time
	 */
	
	public double waiting_time;
	
	/**
	 * String associated to this route
	 */
	public String route;
	
	/**
	 * String associated to this route
	 */
	public ArrayList<Integer> route_array;
	
	/**
	 * Binary indicator: true if the column is artificial
	 */
	public boolean isArtif;
	
	/**
	 * Id of the route
	 */
	
	public int id;
	
	/**
	 * Binary indicator: true if the column is elementary
	 */
	
	public boolean isElementary;
	
	/**
	 * This method creates a new route pattern
	 * @param creator 
	 * @param pricingProblem
	 * @param isArtificial
	 * @param pattern
	 * @param profiles
	 * @param r
	 * @param r_array
	 * @param total_cost
	 * @param total_time
	 * @param total_walk_distance
	 * @param total_reduced_cost
	 * @param total_waiting_time
	 */
	public RoutePattern(String creator,PricingProblem pricingProblem, boolean isArtificial, int[] pattern,String r,ArrayList<Integer>r_array, double total_cost,double total_time,double total_walk_distance,double total_reduced_cost,double total_waiting_time, int walking_loops, double total_reward) {
		super(pricingProblem, isArtificial, creator);
		if(creator.equals("Artificial")) {
			this.isArtif = true;
		}else {
			this.isArtif = false;
		}
		this.yieldVector=pattern;
		this.route = r;
		this.route_array = r_array;
		
		this.reward = total_reward;
		this.cost = total_cost;
		this.time = total_time;
		this.walking_distance = total_walk_distance;
		this.reduced_cost = total_reduced_cost;
		this.waiting_time = total_waiting_time;
		this.walking_loops = walking_loops;
		
		this.id = CG.numColumns;
		CG.numColumns++;
		
		/** String creator: textual description denoting who created the column (some algorithm,
		 * an initial solution, etc.). For debugging purposes.
		 * boolean isArtificial: artificial columns may be added to create an initial feasible solution to the MP.
		 * PricingProblem: the pricing problem to which this column belongs. **/

	}

	/** The equals and hashCode methods are important **/
	@Override
	public boolean equals(Object o) {
		if(this==o)
			return true;
		if(!(o instanceof RoutePattern))
			return false;
		RoutePattern other=(RoutePattern) o;
		return (other.cost == this.cost && Arrays.equals(this.yieldVector, other.yieldVector) && other.route.toString().equals(this.route.toString()));
	}

	@Override
	public int hashCode() {
		return id;
	}

	@Override
	public String toString() {
		return id+" - "+"with value: "+ this.value+" Route pattern: "+Arrays.toString(yieldVector)+" - "+" Actual route: "+route.toString()+" reward: "+this.reward+" time "+time+" walking distance: "+walking_distance+" waiting time: "+waiting_time+" # loops: "+walking_loops+" reduced cost (When created): "+this.reduced_cost+" creator: "+ this.creator;
	}

	
}
