package distanceMatrices;

import java.io.IOException;

import core.ArrayDistanceMatrix;
import dataStructures.DataHandler;
import parameters.GlobalParameters;
import util.GeographicCalculator;

/**
 * This class implements an instance of a distance matrix.
 * 
 * Corresponds to the driving times matrix considering all the requests in the instance.
 * 
 * The current location, corresponds to the location of the worker at the current clock time.
 * 
 * @author nicolas.cabrera-malik
 */
public class DepotToScheduledDrivingTimesMatrix extends ArrayDistanceMatrix{

	/**
	 * Constructs the distance matrix
	 * @throws IOException 
	 */
	
	public DepotToScheduledDrivingTimesMatrix(DataHandler data) throws IOException {
		
		super();
		
		// Number of nodes:
		
			int dimension = data.number_scheduled + 1;
			
			// Initializes the distance matrix:
			
			double[][] distances = new double[dimension][dimension];
			GeographicCalculator euc = new GeographicCalculator();
			
			// Fills the matrix:

				for(int i = 0; i < dimension; i++) {
						
					for(int j = 0; j < dimension; j++) {
						
						distances[i][j] = euc.calc(data.nodes[i].coor_x, data.nodes[i].coor_y, data.nodes[j].coor_x, data.nodes[j].coor_y) * (1/GlobalParameters.DRIVING_SPEED) * 60;
						
					}
						
				}
				
		// Sets the distance matrix:
		
		this.setDistances(distances);
	}
}
