package distanceMatrices;

import java.io.IOException;
import java.util.ArrayList;

import core.ArrayDistanceMatrix;
import dataStructures.DataHandler;
//import util.EuclideanCalculator;
import util.GeographicCalculator;

/**
 * This class implements an instance of a distance matrix.
 * 
 * Corresponds to the driving times matrix considering the requests in a route and the new request.
 * 
 * The current location, corresponds to the location of the worker at the current clock time.
 * 
 * @author nicolas.cabrera-malik
 */
public class RouteToOndemandDrivingTimesMatrix extends ArrayDistanceMatrix{

	/**
	 * Constructs the distance matrix
	 * @throws IOException 
	 */
	
	public RouteToOndemandDrivingTimesMatrix(DataHandler data, ArrayList<Integer> not_served, int current_location,ArrayList<Integer> stops) throws IOException {
		
		super();
		
		// Number of nodes:
		
		int dimension = stops.size()+1;
		ArrayList<Integer> auxiliar = new ArrayList<Integer>();
		for(int i = 0; i < stops.size(); i++) {
			auxiliar.add(stops.get(i));
		}
		auxiliar.add(not_served.get(not_served.size()-1));
				
		// Initializes the distance matrix:
		
		double[][] distances = new double[dimension][dimension];
		GeographicCalculator euc = new GeographicCalculator();
		
		// Fills the matrix:
		
			//Between customers and depot:
		
			//EuclideanCalculator euc = new EuclideanCalculator();
			for(int i = 0; i < dimension; i++) {
					
				for(int j = 0; j < dimension; j++) {

					distances[i][j] = euc.calc(data.nodes[auxiliar.get(i)].coor_x, data.nodes[auxiliar.get(i)].coor_y, data.nodes[auxiliar.get(j)].coor_x, data.nodes[auxiliar.get(j)].coor_y) * (1.0/parameters.GlobalParameters.DRIVING_SPEED) * 60;
					
							//euc.calc(data.nodes[auxiliar.get(i)].coor_x, data.nodes[auxiliar.get(i)].coor_y, data.nodes[auxiliar.get(j)].coor_x, data.nodes[auxiliar.get(j)].coor_y) * (1.0/parameters.GlobalParameters.DRIVING_SPEED) * 60;;
						
				}
					
			}
			
			
		// Sets the distance matrix:
		
		this.setDistances(distances);
	}
}
