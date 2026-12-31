package distanceMatrices;

import java.io.IOException;

import core.ArrayDistanceMatrix;
import dataStructures.DataHandler;
import parameters.GlobalParameters;
import util.GeographicCalculator;

/**
 * This class implements an instance of a distance matrix.
 * 
 * Corresponds to the walking times matrix considering all the requests in the instance.
 * 
 * The current location, corresponds to the location of the worker at the current clock time.
 * 
 * @author nicolas.cabrera-malik
 */
public class DepotToScheduledWalkingTimesMatrix extends ArrayDistanceMatrix{

	/**
	 * Constructs the distance matrix
	 * @throws IOException 
	 */
	
	public DepotToScheduledWalkingTimesMatrix(DataHandler data) throws IOException {
		
		super();
		
		// Number of nodes:
		
		int dimension = data.number_scheduled + 1;
		
		// Initializes the distance matrix:
		
		double[][] distances = new double[dimension][dimension];
		GeographicCalculator euc = new GeographicCalculator();
		
		// Fills the matrix:
		
		for(int i = 0; i < dimension; i++) {
				
			for(int j = 0; j < dimension; j++) {
					
				double dist = euc.calc(data.nodes[i].coor_x, data.nodes[i].coor_y, data.nodes[j].coor_x, data.nodes[j].coor_y);
				
				if(dist <= GlobalParameters.MAX_WD_B2P && i!= 0 && j!= 0) {
					distances[i][j] = dist * (1/GlobalParameters.WALKING_SPEED) * 60;
				}else {
					distances[i][j] = Double.POSITIVE_INFINITY;
				}
					
			}
				
		}

		// Sets the distance matrix:
		
		this.setDistances(distances);
	}
}
