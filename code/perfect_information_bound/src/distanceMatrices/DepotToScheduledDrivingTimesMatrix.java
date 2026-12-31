package distanceMatrices;

import java.io.IOException;

import core.ArrayDistanceMatrix;
import dataStructures.DataHandler;
//import util.EuclideanCalculator;
import util.GeographicCalculator;

/**
 * This class implements an instance of a distance matrix, for the PLRP instances
 * 
 * It holds the driving times in minutes between two nodes
 * 
 * @author nicolas.cabrera-malik
 */
public class DepotToScheduledDrivingTimesMatrix extends ArrayDistanceMatrix{

	/**
	 * Constructs the distance matrix
	 * @throws IOException 
	 */
	
	public DepotToScheduledDrivingTimesMatrix() throws IOException {
		
		super();
		
		// Number of nodes:
		
			int dimension = DataHandler.number_scheduled + 1;
			
			// Initializes the distance matrix:
			
			double[][] distances = new double[dimension][dimension];
			
			// Fills the matrix:
			
				
				//Between customers and depot:
				
				//EuclideanCalculator euc = new EuclideanCalculator();
				GeographicCalculator euc = new GeographicCalculator();
				for(int i = 0; i < dimension; i++) {
						
					for(int j = 0; j < dimension; j++) {
							
						distances[i][j] = euc.calc(DataHandler.nodes[i].coor_x, DataHandler.nodes[i].coor_y, DataHandler.nodes[j].coor_x, DataHandler.nodes[j].coor_y)* (1.0/parameters.GlobalParameters.DRIVING_SPEED) * 60;
							
					}
						
				}
				
		// Sets the distance matrix:
		
		this.setDistances(distances);
	}
}
