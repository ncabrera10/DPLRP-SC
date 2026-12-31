package dataStructures;

/**
 * This class holds the distance/time matrices for the current instance.
 * 
 * Is static. It should only be created once.
 * 
 * @author nicolas.cabrera-malik
 *
 */
public class InstanceMatrices {

	/**
	 * Driving distances
	 */
	public static Double[][] driving_distances;
	
	/**
	 * Driving times
	 */
	public static Double[][] driving_times;
	
	/**
	 * Walking distances
	 */
	public static Double[][] walking_distances;
	
	/**
	 * Walking times
	 */
	public static Double[][] walking_times;
	
	/**
	 * This method creates a new object to hold the instance matrices of the current instance
	 * @param n
	 */
	public InstanceMatrices(int n) {
		driving_distances = new Double[n][n];
		driving_times = new Double[n][n];
		walking_distances = new Double[n][n];
		walking_times = new Double[n][n];
	}
	
}
