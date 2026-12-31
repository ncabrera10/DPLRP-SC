package distanceMatrices;

import java.io.IOException;

import core.ArrayDistanceMatrix;
import dataStructures.DataHandler;
import parameters.GlobalParameters;
//import util.EuclideanCalculator;
import util.GeographicCalculator;

/**
 * This class implements an instance of a distance matrix, for the PLRP instances
 * 
 * It holds the walking times in minutes between two nodes
 * 
 * @author nicolas.cabrera-malik
 */
public class DepotToScheduledWalkingTimesMatrix extends ArrayDistanceMatrix{

	/**
	 * Constructs the distance matrix
	 * @throws IOException 
	 */
	
	public DepotToScheduledWalkingTimesMatrix() throws IOException {
		
		super();
		
		// Number of nodes:
		
					int dimension = DataHandler.number_scheduled + 1;
					
					// Initializes the distance matrix:
					
					double[][] distances = new double[dimension][dimension];
					
					// Fills the matrix:
					
					//EuclideanCalculator euc = new EuclideanCalculator();
					GeographicCalculator euc = new GeographicCalculator();
					
					for(int i = 0; i < dimension; i++) {
							
						for(int j = 0; j < dimension; j++) {
								
							double dist = euc.calc(DataHandler.nodes[i].coor_x, DataHandler.nodes[i].coor_y, DataHandler.nodes[j].coor_x, DataHandler.nodes[j].coor_y);
							if(dist <= GlobalParameters.MAX_WD_B2P && i!= 0 && j!= 0) {
								distances[i][j] = dist * (1.0/GlobalParameters.WALKING_SPEED) * (60);
							}else {
								distances[i][j] = Double.POSITIVE_INFINITY;
							}
								
						}
							
					}

		// Sets the distance matrix:
		
		this.setDistances(distances);
	}
}
