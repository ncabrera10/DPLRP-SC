package distanceMatrices;

import java.io.IOException;
import java.util.ArrayList;

import core.ArrayDistanceMatrix;
import dataStructures.DataHandler;
import util.GeographicCalculator;

/**
 * This class implements an instance of a distance matrix.
 * 
 * Corresponds to the driving times matrix considering only the current location of the worker and the new on demand task.
 * 
 * The current location, corresponds to the location of the worker at the current clock time.
 * 
 * @author nicolas.cabrera-malik
 */
public class DepotToNewRequestDrivingTimesMatrix extends ArrayDistanceMatrix{

	/**
	 * Constructs the distance matrix
	 * @throws IOException 
	 */
	
	public DepotToNewRequestDrivingTimesMatrix(DataHandler data, ArrayList<Integer> not_served) throws IOException {
		
		super();
		
		// Number of nodes:
		
		int dimension = 2;
		ArrayList<Integer> auxiliar = new ArrayList<Integer>();
		auxiliar.add(0);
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
