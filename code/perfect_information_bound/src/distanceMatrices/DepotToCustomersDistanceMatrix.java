package distanceMatrices;

import java.io.IOException;

import core.ArrayDistanceMatrix;
import dataStructures.GraphManager;
import util.EuclideanCalculator;

/**
 * This class implements an instance of a distance matrix, for the PLRP instances
 * 
 * It holds the distances in kilometers between two nodes
 * 
 * @author nicolas.cabrera-malik
 */
public class DepotToCustomersDistanceMatrix extends ArrayDistanceMatrix{

	/**
	 * Constructs the distance matrix
	 * @throws IOException 
	 */
	
	public DepotToCustomersDistanceMatrix(int num_scheduled) throws IOException {
		
		super();
		
		// Number of nodes:
		
		int dimension = num_scheduled + 1;
		
		// Initializes the distance matrix:
		
		double[][] distances = new double[dimension][dimension];
		
		// Fills the matrix:
		
			//Between customers and depot:
		
			EuclideanCalculator euc = new EuclideanCalculator();
			for(int i = 0; i < dimension; i++) {
					
				for(int j = 0; j < dimension; j++) {
						
					distances[i][j] = euc.calc(GraphManager.nodes[i].coor_x, GraphManager.nodes[i].coor_y, GraphManager.nodes[j].coor_x, GraphManager.nodes[j].coor_y);
						
				}
					
			}
			
			
		// Sets the distance matrix:
		
		this.setDistances(distances);
	}
}
